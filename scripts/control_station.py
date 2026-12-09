#!/usr/bin/env python3
"""Linux motor control station. Run with --demo to simulate motors."""
import argparse
import asyncio
import sys
import threading
import time
from collections import OrderedDict
from pathlib import Path

from PySide6.QtCore import Qt, QTimer, Signal, QObject, QEvent, QThread, QProcess
from PySide6.QtGui import QPixmap, QShortcut, QKeySequence, QTransform, QPainter, QPen, QColor, QImageReader
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
    QHBoxLayout, QFormLayout, QLabel, QPushButton, QLineEdit, QSpinBox,
    QDoubleSpinBox, QTabWidget, QGroupBox, QDial, QPlainTextEdit, QCheckBox,
    QProgressBar, QSplitter, QSlider, QComboBox, QToolButton, QDialog,
    QFileDialog, QScrollArea, QMessageBox, QStackedWidget)
from control_station_backend import Station


class Bridge(QObject):
    event = Signal(str, object)

    def __init__(self, args):
        super().__init__()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self.run, args=(args,), daemon=True)
        self.thread.start()

    def run(self, args):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self.jobs = set()
        self.station = Station(self.event.emit, args.demo)
        try:
            self.loop.run_until_complete(self.station.start(args.host, args.port))
        except Exception as exc:
            self.error = str(exc)
            self.ready.set()
            return
        self.ready.set()
        self.loop.run_forever()
        self.loop.close()

    def submit(self, method, *args):
        async def invoke():
            task = asyncio.current_task()
            self.jobs.add(task)
            try:
                if method == "close":
                    pending = [job for job in self.jobs if job is not task]
                    for job in pending:
                        job.cancel()
                    await asyncio.gather(*pending, return_exceptions=True)
                result = getattr(self.station, method)(*args)
                if asyncio.iscoroutine(result):
                    await result
            except asyncio.CancelledError:
                self.event.emit("status", "Operation stopped")
            except Exception as exc:
                self.event.emit("status", f"Error: {exc}")
            finally:
                self.jobs.discard(task)
        return asyncio.run_coroutine_threadsafe(invoke(), self.loop)


class TmlSwitch(QCheckBox):
    """Checkable control with a drawn sliding switch for the TML drive."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setMinimumWidth(205)
        self.setFixedHeight(36)

    def hitButton(self, position):
        # QCheckBox's default hit area only covers its native (invisible) indicator
        # and text; the switch is painted manually across the whole widget.
        return self.rect().contains(position)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        enabled = self.isEnabled()
        checked = self.isChecked()
        text_color = QColor("#202833" if enabled else "#89919b")
        track_color = QColor("#26a69a" if checked else "#46515f")
        if not enabled:
            track_color = QColor("#343b45")
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(track_color)
        track = self.rect().adjusted(self.width() - 55, 6, -3, -6)
        painter.drawRoundedRect(track, track.height() / 2, track.height() / 2)
        thumb_diameter = track.height() - 6
        thumb_x = track.left() + 3 if not checked else track.right() - thumb_diameter - 3
        painter.setBrush(QColor("#ffffff" if enabled else "#89919b"))
        painter.drawEllipse(thumb_x, track.top() + 3, thumb_diameter, thumb_diameter)
        painter.setPen(text_color)
        painter.drawText(self.rect().adjusted(2, 0, -62, 0),
                         Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
                         "TML + DRIVE")


class InpaintWorker(QObject):
    frame = Signal(object)
    log = Signal(str)
    finished = Signal(bool, str)

    def __init__(self, session_dir: Path, output_dir: Path):
        super().__init__()
        self.session_dir = session_dir
        self.output_dir = output_dir

    def run(self):
        try:
            from multiview_inpaint_facade import process_session

            image_output = self.output_dir / "images"
            masks_output = self.output_dir / "masks"
            report_path = self.output_dir / "multiview_report.json"
            self.output_dir.mkdir(parents=True, exist_ok=False)
            self.log.emit(f"MVI · {self.session_dir}")
            self.log.emit(f"OUTPUT · {self.output_dir}")

            def on_frame(item):
                self.frame.emit(item)
                self.log.emit(
                    f"FRAME {item['index']}/{item['total']} · {item['capture']} · "
                    f"{item['status']} · {item['replaced_pixel_fraction']:.2%} replaced · "
                    f"{item['aligned_neighbor_count']} aligned views · "
                    f"{item['filtered_candidate_fraction']:.2%} coherent candidates"
                )

            report = process_session(self.session_dir, image_output, masks_output,
                                     report_path, frame_callback=on_frame)
            for filename in ("manifest.jsonl",):
                source = self.session_dir / filename
                if source.exists():
                    import shutil
                    shutil.copy2(source, self.output_dir / filename)
            metadata = self.session_dir / "metadata"
            if metadata.exists():
                import shutil
                shutil.copytree(metadata, self.output_dir / "metadata")
            self.finished.emit(True, f"MVI COMPLETE · {report['filled_images']}/{report['image_count']} images modified")
        except Exception as exc:
            self.finished.emit(False, f"MVI ERROR · {exc}")


class FrameBoard(QWidget):
    """Scrollable frame map; capture zero starts at the upper-right corner."""
    selected = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.paths: list[Path] = []
        self.thumb_cache: OrderedDict[str, QPixmap] = OrderedDict()
        self.columns = 4
        self.tile_w = 166
        self.tile_h = 124
        self.setMinimumSize(self.columns * self.tile_w, self.tile_h)

    def set_paths(self, paths):
        self.paths = [Path(path) for path in paths]
        self.thumb_cache.clear()
        rows = max(1, (len(self.paths) + self.columns - 1) // self.columns)
        self.setMinimumSize(self.columns * self.tile_w, rows * self.tile_h)
        self.updateGeometry()
        self.update()

    def append_path(self, path):
        self.paths.append(Path(path))
        rows = max(1, (len(self.paths) + self.columns - 1) // self.columns)
        self.setMinimumSize(self.columns * self.tile_w, rows * self.tile_h)
        self.updateGeometry()
        self.update()

    def thumbnail(self, path):
        key = str(path)
        if key in self.thumb_cache:
            self.thumb_cache.move_to_end(key)
            return self.thumb_cache[key]
        reader = QImageReader(key)
        reader.setAutoTransform(True)
        reader.setScaledSize(reader.size().scaled(self.tile_w - 10, self.tile_h - 28,
                                                  Qt.AspectRatioMode.KeepAspectRatio))
        pixmap = QPixmap.fromImageReader(reader)
        if not pixmap.isNull():
            pixmap = pixmap.scaled(self.tile_w - 10, self.tile_h - 28,
                                   Qt.AspectRatioMode.KeepAspectRatio,
                                   Qt.TransformationMode.SmoothTransformation)
        self.thumb_cache[key] = pixmap
        while len(self.thumb_cache) > 220:
            self.thumb_cache.popitem(last=False)
        return pixmap

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(event.rect(), QColor("#f7f7f7"))
        first_row = max(0, event.rect().top() // self.tile_h)
        last_row = min((len(self.paths) - 1) // self.columns, event.rect().bottom() // self.tile_h)
        for row in range(first_row, last_row + 1):
            for column in range(self.columns):
                index = row * self.columns + (self.columns - 1 - column)
                if index >= len(self.paths):
                    continue
                x, y = column * self.tile_w, row * self.tile_h
                tile = self.thumbnail(self.paths[index])
                tile_rect = tile.rect()
                left = x + (self.tile_w - tile_rect.width()) // 2
                top = y + 5
                painter.setPen(QPen(QColor("#dddddd"), 1))
                painter.setBrush(QColor("white"))
                painter.drawRoundedRect(x + 3, y + 3, self.tile_w - 6, self.tile_h - 6, 5, 5)
                if not tile.isNull():
                    painter.drawPixmap(left, top, tile)
                painter.setPen(QColor("#333333"))
                painter.drawText(x + 7, y + self.tile_h - 8,
                                 f"{index + 1:04d} · {self.paths[index].name[:15]}")
        painter.end()

    def mousePressEvent(self, event):
        if event.button() != Qt.MouseButton.LeftButton:
            return
        column = int(event.position().x() // self.tile_w)
        row = int(event.position().y() // self.tile_h)
        index = row * self.columns + (self.columns - 1 - column)
        if 0 <= index < len(self.paths):
            self.selected.emit(str(self.paths[index]))


class JogDial(QDial):
    """Circular PINE position trim; mouse dragging changes a raw-position target."""
    dragStarted = Signal()

    def __init__(self):
        super().__init__()
        self.setRange(-100, 100)
        self.setValue(0)
        self.setNotchesVisible(True)
        self.setMinimumSize(140, 140)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.held = False
        self.anchor_position = 0.

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.held = True
            self.dragStarted.emit()
            self.setProperty("jogging", True)
            self.style().unpolish(self)
            self.style().polish(self)
            super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        self.reset()

    def reset(self):
        self.held = False
        self.setProperty("jogging", False)
        self.style().unpolish(self)
        self.style().polish(self)

    def wheelEvent(self, event):
        event.ignore()

    def keyPressEvent(self, event):
        event.ignore()


class LinearAxis(QSlider):
    """Fine absolute-position target while held; zero at the top."""
    def __init__(self):
        super().__init__(Qt.Orientation.Vertical)
        self.travel_mm = 1500.
        self.setRange(0, 15000)  # 0.1 mm per slider step
        self.setInvertedAppearance(True)
        self.setTickPosition(QSlider.TickPosition.TicksBothSides)
        self.setTickInterval(2500)
        self.setMinimumHeight(220)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.held = False

    def set_travel_mm(self, travel_mm):
        self.travel_mm = max(.1, float(travel_mm))
        maximum = max(1, int(self.travel_mm * 10))
        self.setRange(0, maximum)
        self.setTickInterval(max(1, maximum // 6))
        self.setValue(min(self.value(), maximum))

    def update_target(self, event):
        fraction = (event.position().y() - 12) / max(1, self.height() - 24)
        self.setValue(round(max(0., min(1., fraction)) * self.maximum()))

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.held = True
            self.setProperty("jogging", True)
            self.style().unpolish(self)
            self.style().polish(self)
            self.setSliderDown(True)
            self.update_target(event)

    def mouseMoveEvent(self, event):
        if self.held:
            self.update_target(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            super().mouseReleaseEvent(event)
            self.reset()

    def reset(self):
        self.held = False
        self.setSliderDown(False)
        self.setProperty("jogging", False)
        self.style().unpolish(self)
        self.style().polish(self)

    def wheelEvent(self, event):
        event.ignore()

    def keyPressEvent(self, event):
        event.ignore()


class Window(QMainWindow):
    def __init__(self, bridge, args):
        super().__init__()
        self.bridge = bridge
        self.demo_mode = args.demo
        self.connected = set()
        self.busy = False
        self.phone = False
        self.tml_available = bool(args.demo)
        self.tml_enabled = False
        self.station_ready = False
        self.zaber_homing = False
        self.zaber_homed = False
        self.zaber_target_active = False
        self.positions = {"pine1": 0., "pine2": 0., "zaber": 0.}
        self.pine_target_active = {"pine1": False, "pine2": False}
        self.pine_targets_ui = {"pine1": None, "pine2": None}
        demo_units = 200. if self.demo_mode else 0.
        self.pine_units_per_revolution = {"pine1": demo_units, "pine2": demo_units}
        self.pine_units_fields = {}
        self.loop_demo_active = False
        self.loop_demo_starting = False
        self.manual_pass_completed = 0
        self.scan_active = False
        self.detected_details = {"pine": None, "zaber": None}
        self.frame_time = 0
        self.setWindowTitle("GridSim · Motor control station" + (" · DEMO" if args.demo else ""))
        screen = QApplication.primaryScreen()
        available = screen.availableGeometry() if screen is not None else None
        if available is None:
            self.resize(1400, 850)
        else:
            self.resize(max(720, min(1500, available.width() - 32)),
                        max(480, min(900, available.height() - 32)))
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        brand_row = QHBoxLayout()
        heading = QLabel()
        logo = QPixmap(str(Path(__file__).resolve().parent / "assets" / "deploya-wordmark.png"))
        heading.setPixmap(logo.scaledToHeight(42, Qt.TransformationMode.SmoothTransformation))
        heading.setAccessibleName("déploya:robotics")
        brand_row.addWidget(heading)
        brand_row.addSpacing(16)
        product_name = QLabel("CONTROL STATION")
        product_name.setStyleSheet("font: 700 19px Helvetica; color: #000000; letter-spacing: 1px")
        brand_row.addWidget(product_name)
        if args.demo:
            demo_tag = QLabel("DEMO")
            demo_tag.setStyleSheet("font: 700 11px 'DejaVu Sans Mono'; color: #DB000D; padding: 5px 9px; border: 1px solid #DB000D")
            brand_row.addWidget(demo_tag)
        brand_row.addStretch()
        self.stop_button = QPushButton("STOP ALL  ·  Esc")
        self.stop_button.setStyleSheet(
            "background: #DB000D; color: white; font-size: 15px; "
            "font-weight: 700; padding: 9px 18px; border: 1px solid #a9000a; border-radius: 6px"
        )
        self.stop_button.clicked.connect(self.stop)
        brand_row.addWidget(self.stop_button)
        layout.addLayout(brand_row)
        bar = QHBoxLayout()
        self.detect = QPushButton("Detect")
        self.detect.clicked.connect(lambda: self.detect_all(automatic=True))
        bar.addWidget(self.detect)
        self.usb = QLineEdit()
        self.usb.setPlaceholderText("Zaber USB")
        self.ble = QLineEdit()
        self.ble.setPlaceholderText("PINE BLE")
        self.ports = []
        for label, default in (("PINE A", 1), ("PINE B", 2)):
            spin = QSpinBox()
            spin.setRange(1, 4)
            spin.setValue(default)
            self.ports.append(spin)
        self.settings_button = QToolButton()
        self.settings_button.setText("⚙")
        self.settings_button.setToolTip("Connection settings and detected devices")
        self.settings_button.setAccessibleName("Connection settings")
        self.settings_button.clicked.connect(self.open_settings)
        bar.addWidget(self.settings_button)
        bar.addStretch()
        layout.addLayout(bar)
        status_row = QHBoxLayout()
        self.pine_status = QLabel()
        self.zaber_status = QLabel()
        self.iphone_status = QLabel()
        for badge in (self.pine_status, self.zaber_status, self.iphone_status):
            status_row.addWidget(badge)
        status_row.addStretch(1)
        self.phone_connect = QPushButton("Connect")
        self.phone_connect.setEnabled(False)
        status_row.addWidget(self.phone_connect)
        layout.addLayout(status_row)
        split = QSplitter()
        layout.addWidget(split, 1)
        self.tabs = QTabWidget()
        split.addWidget(self.tabs)
        controls = QWidget()
        controls_layout = QVBoxLayout(controls)
        row = QHBoxLayout()
        self.dials = {}
        self.labels = {}
        self.pine_target_labels = {}
        self.axis_boxes = {}
        self.speeds = {}
        self.reference_buttons = {}
        self.reference_button_text = {}
        for key, title in (("pine1", "PINE · Motor A"), ("pine2", "PINE · Motor B"), ("zaber", "Zaber · Axis 1")):
            box = QGroupBox(title)
            column = QVBoxLayout(box)
            readout = QLabel("— mm" if key == "zaber" else "— raw units")
            readout.setAlignment(Qt.AlignmentFlag.AlignCenter)
            column.addWidget(readout)
            self.labels[key] = readout
            if key in ("pine1", "pine2"):
                target_readout = QLabel("TARGET · — raw")
                target_readout.setAlignment(Qt.AlignmentFlag.AlignCenter)
                column.addWidget(target_readout)
                self.pine_target_labels[key] = target_readout
            if key == "zaber":
                self.zaber_min_label = QLabel("0 mm")
                column.addWidget(self.zaber_min_label, alignment=Qt.AlignmentFlag.AlignHCenter)
            dial = LinearAxis() if key == "zaber" else JogDial()
            dial.valueChanged.connect(lambda _, k=key: self.send_jog(k))
            if key == "zaber":
                dial.sliderReleased.connect(self.release_zaber_target)
            else:
                dial.dragStarted.connect(lambda k=key, d=dial: setattr(d, "anchor_position", self.positions[k] - d.value()))
                dial.sliderReleased.connect(lambda k=key: self.release_pine_target(k))
            column.addWidget(dial, alignment=Qt.AlignmentFlag.AlignHCenter)
            if key == "zaber":
                self.zaber_max_label = QLabel("1500 mm")
                column.addWidget(self.zaber_max_label, alignment=Qt.AlignmentFlag.AlignHCenter)
                self.zaber_target_label = QLabel("TARGET · — mm")
                column.addWidget(self.zaber_target_label)
            self.dials[key] = dial
            speed = QDoubleSpinBox() if key == "zaber" else QSpinBox()
            speed.setRange(.001 if key == "zaber" else 1, 100)
            if key == "zaber":
                speed.setDecimals(3)
                speed.setSingleStep(.1)
            speed.setValue(10 if key == "zaber" else 1)
            speed.setSuffix(" mm/s" if key == "zaber" else " %")
            speed.valueChanged.connect(lambda value, k=key: self.bridge.submit("set_speed", k, value))
            self.speeds[key] = speed
            column.addWidget(speed)
            button = QPushButton("Home to switch" if key == "zaber" else "Set visual reference")
            button.setProperty("working", False)
            self.reference_buttons[key] = button
            self.reference_button_text[key] = button.text()
            button.clicked.connect(lambda _, k=key, b=button: self.run_reference(k, False, b))
            column.addWidget(button)
            if key == "zaber":
                self.zaber_home_button = button
            if key != "zaber":
                button = QPushButton("Return to reference")
                button.setProperty("working", False)
                self.reference_buttons[f"{key}_return"] = button
                self.reference_button_text[f"{key}_return"] = button.text()
                button.clicked.connect(lambda _, k=key, b=button: self.run_reference(k, True, b))
                column.addWidget(button)
            self.axis_boxes[key] = box
            box.setEnabled(False)
            row.addWidget(box)
        controls_layout.addLayout(row)
        note = QLabel("PINE · RELATIVE POSITION · VISUAL REF")
        note.setWordWrap(True)
        controls_layout.addWidget(note)
        self.tml_box = QGroupBox("TECHNOSOFT · AXIS 127 · BACK-EMF SPEED")
        tml_layout = QVBoxLayout(self.tml_box)
        tml_row = QHBoxLayout()
        tml_layout.addLayout(tml_row)
        self.tml_enable_button = TmlSwitch()
        self.tml_enable_button.toggled.connect(self.toggle_tml)
        tml_row.addWidget(self.tml_enable_button)
        self.tml_speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.tml_speed_slider.setRange(-50, 50)
        self.tml_speed_slider.setSingleStep(1)
        self.tml_speed_slider.setPageStep(5)
        self.tml_speed_slider.setTickInterval(10)
        self.tml_speed_slider.setTickPosition(QSlider.TickPosition.TicksBelow)
        self.tml_speed_slider.setToolTip("Manual gearbox output speed target; max ±5 rpm")
        self.tml_speed_slider.setMinimumWidth(180)
        self.tml_speed_slider.valueChanged.connect(self.update_tml_speed_slider)
        tml_row.addWidget(self.tml_speed_slider)
        self.tml_speed_label = QLabel("0.0 rpm")
        self.tml_speed_label.setMinimumWidth(70)
        tml_row.addWidget(self.tml_speed_label)
        self.tml_state_label = QLabel("TML ROS node not connected")
        if self.demo_mode:
            self.tml_state_label.setText("DEMO · simulated TML, no hardware")
        tml_row.addWidget(self.tml_state_label, 1)
        self.tml_telemetry_label = QLabel("Speed — rpm · Current — A")
        tml_row.addWidget(self.tml_telemetry_label)
        self.tml_log = QPlainTextEdit()
        self.tml_log.setReadOnly(True)
        self.tml_log.setMaximumBlockCount(300)
        self.tml_log.setPlaceholderText("TML ROS node output will appear here when enabled.")
        self.tml_log.setFixedHeight(110)
        tml_layout.addWidget(self.tml_log)
        controls_layout.addWidget(self.tml_box)
        requirements = QGroupBox("Required devices")
        requirements_row = QHBoxLayout(requirements)
        self.require_pine = QCheckBox("PINE II")
        self.require_pine.setChecked(False)
        self.require_zaber = QCheckBox("Zaber")
        self.require_zaber.setChecked(True)
        self.require_iphone = QCheckBox("iPhone")
        self.require_iphone.setChecked(True)
        for toggle in (self.require_pine, self.require_zaber, self.require_iphone):
            toggle.toggled.connect(self.device_requirements_changed)
            requirements_row.addWidget(toggle)
        requirements_row.addStretch(1)
        controls_layout.addWidget(requirements)
        self.loop_demo_button = QPushButton("LOOP DEMO · 300–900 mm")
        self.loop_demo_button.clicked.connect(self.toggle_loop_demo)
        controls_layout.addWidget(self.loop_demo_button)
        controls_layout.addStretch()
        controls_scroll = QScrollArea()
        controls_scroll.setWidgetResizable(True)
        controls_scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        controls_scroll.setWidget(controls)
        self.tabs.addTab(controls_scroll, "Manual control")
        camera_panel = QWidget()
        camera_form = QFormLayout(camera_panel)
        self.camera_settings = {}
        self.camera_device = QComboBox()
        self.camera_resolution = QComboBox()
        self.camera_device.currentIndexChanged.connect(lambda _: self.send_camera_setting("camera_id", self.camera_device.currentData()))
        self.camera_resolution.currentIndexChanged.connect(lambda _: self.send_camera_setting("resolution_id", self.camera_resolution.currentData()))
        camera_form.addRow("CAMERA", self.camera_device)
        camera_form.addRow("PHOTO PX", self.camera_resolution)
        self.focus_lock = QCheckBox("LOCK")
        self.focus_lock.toggled.connect(lambda value: self.send_camera_setting("focus_locked", value))
        camera_form.addRow("FOCUS", self.focus_lock)
        self.focus_position = QDoubleSpinBox()
        self.focus_position.setRange(0, 1); self.focus_position.setSingleStep(.01)
        self.focus_position.valueChanged.connect(lambda value: self.send_camera_setting("focus_position", value))
        camera_form.addRow("LENS", self.focus_position)
        self.exposure_lock = QCheckBox("LOCK")
        self.exposure_lock.toggled.connect(lambda value: self.send_camera_setting("exposure_locked", value))
        camera_form.addRow("EXPOSURE", self.exposure_lock)
        self.iso = QDoubleSpinBox(); self.iso.setDecimals(0); self.iso.setSingleStep(10)
        self.iso.valueChanged.connect(lambda value: self.send_camera_setting("iso", value))
        camera_form.addRow("ISO", self.iso)
        self.shutter = QDoubleSpinBox(); self.shutter.setDecimals(5); self.shutter.setSingleStep(.001)
        self.shutter.valueChanged.connect(lambda value: self.send_camera_setting("shutter_seconds", value))
        camera_form.addRow("SHUTTER S", self.shutter)
        self.exposure_bias = QDoubleSpinBox(); self.exposure_bias.setDecimals(1); self.exposure_bias.setSingleStep(.1)
        self.exposure_bias.valueChanged.connect(lambda value: self.send_camera_setting("exposure_bias", value))
        camera_form.addRow("EV", self.exposure_bias)
        self.white_balance_lock = QCheckBox("LOCK")
        self.white_balance_lock.toggled.connect(lambda value: self.send_camera_setting("white_balance_locked", value))
        camera_form.addRow("WHITE BALANCE", self.white_balance_lock)
        self.photogrammetry = QPushButton("LOCK FOR PASS")
        self.photogrammetry.clicked.connect(lambda: self.send_camera_setting("photogrammetry", True))
        camera_form.addRow(self.photogrammetry)
        self.unlock_camera = QPushButton("END PASS · UNLOCK")
        self.unlock_camera.clicked.connect(lambda: self.send_camera_setting("photogrammetry", False))
        camera_form.addRow(self.unlock_camera)
        self.camera_settings_status = QLabel("IPHONE · WAITING")
        camera_form.addRow(self.camera_settings_status)
        camera_scroll = QScrollArea()
        camera_scroll.setWidgetResizable(True)
        camera_scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        camera_scroll.setWidget(camera_panel)
        self.tabs.addTab(camera_scroll, "Camera")
        recording = QWidget()
        recording_layout = QVBoxLayout(recording)
        form = QFormLayout()
        recording_layout.addLayout(form)
        self.fields = {}
        for key, label, default, minimum, maximum in (
            ("start", "Start (mm)", 0, -100000, 100000),
            ("end", "End (mm)", 2, -100000, 100000),
            ("step", "Step (mm)", 1, .001, 100000),
            ("speed", "Travel speed (mm/s)", 40, .001, 100),
            ("settle", "Settle before photo (s)", .1, 0, 60),
            ("timeout", "Photo/upload timeout (s)", 60, 1, 600)):
            spin = QDoubleSpinBox()
            spin.setDecimals(3)
            spin.setRange(minimum, maximum)
            spin.setValue(default)
            self.fields[key] = spin
            form.addRow(label.upper(), spin)
        self.pass_count = QSpinBox()
        self.pass_count.setRange(1, 100)
        self.pass_count.setValue(3)
        form.addRow("VERTICAL PASSES", self.pass_count)
        self.pass_spacing = QDoubleSpinBox()
        self.pass_spacing.setDecimals(1)
        self.pass_spacing.setRange(-10000, 10000)
        self.pass_spacing.setValue(200.0)
        self.pass_spacing.setSuffix(" mm")
        self.pass_spacing.valueChanged.connect(self.update_pass_status)
        form.addRow("MANUAL HORIZONTAL STEP (mm)", self.pass_spacing)
        self.start_current = QCheckBox("Start at current Zaber position")
        self.start_current.setChecked(True)
        self.fields["start"].setEnabled(False)
        self.start_current.toggled.connect(lambda value: self.fields["start"].setEnabled(not value))
        form.addRow(self.start_current)
        self.output = QLineEdit("captures/concrete_wall")
        form.addRow("OUTPUT", self.output)
        self.record = QPushButton("Scan")
        self.record.clicked.connect(self.start_recording)
        form.addRow(self.record)
        pass_row = QHBoxLayout()
        self.pass_status = QLabel("PASS 1 / 3 READY")
        self.pass_count.valueChanged.connect(self.update_pass_status)
        pass_row.addWidget(self.pass_status, 1)
        self.reset_passes_button = QPushButton("Reset Pass Set")
        self.reset_passes_button.clicked.connect(self.reset_pass_set)
        pass_row.addWidget(self.reset_passes_button)
        form.addRow(pass_row)
        self.progress = QProgressBar()
        self.progress.setValue(0)
        form.addRow(self.progress)
        self.scan_limit = QLabel("MAX 1000 PHOTOS · ZABER LIMITS ACTIVE")
        form.addRow(self.scan_limit)
        recording_scroll = QScrollArea()
        recording_scroll.setWidgetResizable(True)
        recording_scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        recording_scroll.setWidget(recording)
        self.tabs.addTab(recording_scroll, "Photo recording")
        self.recording_tab = recording_scroll
        self.create_processing_controls(recording_layout)
        self.create_frame_view_tab()
        camera_box = QWidget()
        camera_layout = QVBoxLayout(camera_box)
        self.camera_status = QLabel("CAMERA · WAITING")
        camera_layout.addWidget(self.camera_status)
        self.camera = QLabel(" ")
        self.camera.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.camera.setMinimumSize(360, 240)
        self.camera.setStyleSheet("background: #080e17; border: 1px solid #304155; border-radius: 12px")
        camera_layout.addWidget(self.camera, 1)
        self.side_stack = QStackedWidget()
        self.side_stack.addWidget(camera_box)
        self.side_stack.addWidget(self.frame_display)
        split.addWidget(self.side_stack)
        split.setSizes([760, 700])
        actions = QHBoxLayout()
        self.quit_button = QPushButton("Quit · Ctrl+Q")
        self.quit_button.clicked.connect(self.close)
        actions.addStretch()
        actions.addWidget(self.quit_button)
        layout.addLayout(actions)
        self.log_label = QLabel("STATION LOG")
        self.log_label.setStyleSheet(
            "font: 700 13px 'DejaVu Sans Mono'; color: #DB000D; padding: 3px 2px"
        )
        layout.addWidget(self.log_label)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1000)
        self.log.setMinimumHeight(80)
        self.log.setMaximumHeight(140)
        self.log.setStyleSheet(
            "QPlainTextEdit { background: #171c22; color: #f4f7fa; "
            "border: 2px solid #697783; border-radius: 6px; "
            "font: 12px 'DejaVu Sans Mono'; padding: 7px; }"
        )
        layout.addWidget(self.log)
        QShortcut(QKeySequence("Escape"), self, activated=self.stop)
        QShortcut(QKeySequence("Ctrl+Q"), self, activated=self.close)
        self.tabs.currentChanged.connect(self.release_jogs)
        self.tabs.currentChanged.connect(self.update_side_panel)
        QApplication.instance().installEventFilter(self)
        bridge.event.connect(self.on_event)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.heartbeat)
        self.timer.start(100)
        self.auto_detect_timer = QTimer(self)
        self.auto_detect_timer.setInterval(15000)
        self.auto_detect_timer.timeout.connect(self.auto_detect_missing)
        self.auto_detect_timer.start()
        self.auto_detection_running = False
        self.detection_running = False
        QTimer.singleShot(250, lambda: self.detect_all(automatic=True))
        self.refresh()

    def create_frame_view_tab(self):
        panel = QWidget()
        self.frame_view_panel = panel
        layout = QVBoxLayout(panel)
        self.inspector_title = QLabel("Select a frame in the gallery")
        layout.addWidget(self.inspector_title)
        self.frame_inspector = QLabel(" ")
        self.frame_inspector.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.frame_inspector.setMinimumSize(280, 200)
        self.frame_inspector.setStyleSheet("background: #080e17; border-radius: 8px")
        layout.addWidget(self.frame_inspector, 1)
        self.tabs.addTab(panel, "Frame View")

        self.frame_display = QTabWidget()
        self.pre_board = self.make_frame_view()
        self.post_board = self.make_frame_view()
        self.frame_display.addTab(self.pre_board, "Original frames")
        self.frame_display.addTab(self.post_board, "Processed frames")
        self.inpaint_thread = None
        self.inpaint_worker = None
        self.pix4d_process = None
        latest = self.latest_capture_session(Path("captures/concrete_wall"))
        if latest is not None:
            self.load_frame_session(latest)

    def create_processing_controls(self, parent_layout):
        group = QGroupBox("Image processing")
        layout = QVBoxLayout(group)
        path_row = QHBoxLayout()
        self.frame_session = QLineEdit("captures/concrete_wall")
        path_row.addWidget(self.frame_session, 1)
        browse_session = QPushButton("Browse session")
        browse_session.clicked.connect(self.browse_frame_session)
        path_row.addWidget(browse_session)
        layout.addLayout(path_row)

        actions = QHBoxLayout()
        self.inpaint_button = QPushButton("Multi-view inpainting")
        self.inpaint_button.clicked.connect(self.start_inpainting)
        actions.addWidget(self.inpaint_button)
        self.pix4d_last = QSpinBox()
        self.pix4d_last.setRange(3, 1000)
        self.pix4d_last.setValue(18)
        self.pix4d_pose = QComboBox()
        self.pix4d_pose.addItem("No position priors", "none")
        self.pix4d_pose.addItem("Zaber position priors", "zaber")
        actions.addWidget(QLabel("PIX4D FRAMES"))
        actions.addWidget(self.pix4d_last)
        actions.addWidget(self.pix4d_pose)
        self.pix4d_button = QPushButton("Run Pix4D")
        self.pix4d_button.setEnabled(False)
        self.pix4d_button.clicked.connect(self.start_pix4d)
        actions.addWidget(self.pix4d_button)
        layout.addLayout(actions)

        self.mvi_progress = QProgressBar()
        self.mvi_progress.setValue(0)
        layout.addWidget(self.mvi_progress)
        self.frame_log = QPlainTextEdit()
        self.frame_log.setReadOnly(True)
        self.frame_log.setMaximumBlockCount(1000)
        self.frame_log.setMaximumHeight(120)
        layout.addWidget(self.frame_log)
        parent_layout.addWidget(group)

    @staticmethod
    def latest_capture_session(root):
        root = root.expanduser()
        sessions = [path for path in root.glob("session_*")
                    if (path / "images").is_dir() and any((path / "images").glob("*.jpg"))]
        return max(sessions, key=lambda path: path.stat().st_mtime) if sessions else None

    def make_frame_view(self):
        board = FrameBoard()
        scroll = QScrollArea()
        scroll.setWidget(board)
        scroll.setWidgetResizable(False)
        board.selected.connect(self.select_frame)
        return scroll
    @staticmethod
    def show_frame_preview(path, target):
        reader = QImageReader(path)
        reader.setAutoTransform(True)
        reader.setScaledSize(reader.size().scaled(1800, 1300, Qt.AspectRatioMode.KeepAspectRatio))
        pixmap = QPixmap.fromImageReader(reader)
        if not pixmap.isNull():
            target.setPixmap(pixmap.scaled(target.size(), Qt.AspectRatioMode.KeepAspectRatio,
                                           Qt.TransformationMode.SmoothTransformation))

    def select_frame(self, path):
        self.show_frame_preview(path, self.frame_inspector)
        self.inspector_title.setText(Path(path).name)

    def update_side_panel(self, index):
        self.side_stack.setCurrentIndex(1 if self.tabs.widget(index) is self.frame_view_panel else 0)

    def browse_frame_session(self):
        path = QFileDialog.getExistingDirectory(self, "Capture session", self.frame_session.text())
        if path:
            self.frame_session.setText(path)
            self.load_frame_session(Path(path))

    def load_frame_session(self, session_dir):
        self.frame_session.setText(str(session_dir))
        image_dir = Path(session_dir) / "images"
        files = sorted([*image_dir.glob("*.jpg"), *image_dir.glob("*.jpeg")])
        self.pre_board.widget().set_paths(files)
        output_dir = self.processed_output_for_session(session_dir)
        processed = sorted([*(output_dir / "images").glob("*.jpg"),
                            *(output_dir / "images").glob("*.jpeg")])
        self.post_board.widget().set_paths(processed)
        if files:
            self.select_frame(str(files[0]))
        self.pix4d_button.setEnabled((output_dir / "metadata").is_dir() and bool(processed))

    def processed_output_for_session(self, session_dir):
        session_dir = Path(session_dir).expanduser()
        processed_root = session_dir.parent / "processed"
        candidates = [path for path in processed_root.glob(f"{session_dir.name}_mvi*")
                      if (path / "images").is_dir()]
        if candidates:
            return max(candidates, key=lambda path: path.stat().st_mtime)
        return processed_root / f"{session_dir.name}_mvi"

    def next_processed_output_for_session(self, session_dir):
        output_dir = self.processed_output_for_session(session_dir)
        if not output_dir.exists():
            return output_dir
        version = 2
        while True:
            candidate = output_dir.parent / f"{Path(session_dir).name}_mvi_v{version}"
            if not candidate.exists():
                return candidate
            version += 1

    def load_pre_frames(self):
        self.load_frame_session(Path(self.frame_session.text()).expanduser())

    def start_inpainting(self):
        session_dir = Path(self.frame_session.text()).expanduser()
        if not (session_dir / "images").is_dir():
            QMessageBox.warning(self, "Photo recording", "Choose a capture session containing an images folder.")
            return
        output_dir = self.next_processed_output_for_session(session_dir)
        self.load_pre_frames()
        self.post_board.widget().set_paths([])
        self.frame_display.setCurrentIndex(1)
        self.mvi_progress.setRange(0, 0)
        self.inpaint_button.setEnabled(False)
        self.pix4d_button.setEnabled(False)
        self.frame_log.appendPlainText("MVI · START")
        self.tabs.setCurrentWidget(self.recording_tab)
        self.inpaint_thread = QThread(self)
        self.inpaint_worker = InpaintWorker(session_dir, output_dir)
        self.inpaint_worker.moveToThread(self.inpaint_thread)
        self.inpaint_thread.started.connect(self.inpaint_worker.run)
        self.inpaint_worker.frame.connect(self.on_inpaint_frame)
        self.inpaint_worker.log.connect(self.frame_log.appendPlainText)
        self.inpaint_worker.finished.connect(self.on_inpaint_finished)
        self.inpaint_worker.finished.connect(self.inpaint_thread.quit)
        self.inpaint_thread.finished.connect(self.inpaint_worker.deleteLater)
        self.inpaint_thread.finished.connect(self.inpaint_thread.deleteLater)
        self.inpaint_thread.start()

    def on_inpaint_frame(self, item):
        board = self.post_board.widget()
        board.append_path(item["image_path"])
        self.mvi_progress.setRange(0, item["total"])
        self.mvi_progress.setValue(item["index"])

    def on_inpaint_finished(self, success, message):
        self.inpaint_button.setEnabled(True)
        self.mvi_progress.setRange(0, 1)
        self.mvi_progress.setValue(1 if success else 0)
        self.frame_log.appendPlainText(message)
        output_dir = self.processed_output_for_session(Path(self.frame_session.text()))
        self.pix4d_button.setEnabled(success and (output_dir / "metadata").is_dir())
        if success:
            self.load_frame_session(Path(self.frame_session.text()).expanduser())
        self.inpaint_worker = None
        self.inpaint_thread = None

    def start_pix4d(self):
        session_dir = self.processed_output_for_session(Path(self.frame_session.text()))
        if not (session_dir / "images").is_dir() or not (session_dir / "metadata").is_dir():
            QMessageBox.warning(self, "Pix4D", "Run multi-view inpainting first or choose a processed capture set.")
            return
        if self.pix4d_process is not None:
            return
        script = Path(__file__).resolve().parent / "pix4d_iphone_smoke.py"
        command = [sys.executable, str(script), "--session-dir", str(session_dir),
                   "--last", str(self.pix4d_last.value()),
                   "--pose-source", self.pix4d_pose.currentData()]
        self.frame_log.appendPlainText("PIX4D · " + " ".join(command))
        self.pix4d_process = QProcess(self)
        self.pix4d_process.setWorkingDirectory(str(Path(__file__).resolve().parent.parent))
        self.pix4d_process.readyReadStandardOutput.connect(self.read_pix4d_output)
        self.pix4d_process.readyReadStandardError.connect(self.read_pix4d_error)
        self.pix4d_process.finished.connect(self.pix4d_finished)
        self.pix4d_button.setEnabled(False)
        self.pix4d_process.start(sys.executable, command[1:])

    def read_pix4d_output(self):
        if self.pix4d_process:
            data = bytes(self.pix4d_process.readAllStandardOutput()).decode(errors="replace")
            if data:
                self.frame_log.appendPlainText(data.rstrip())

    def read_pix4d_error(self):
        if self.pix4d_process:
            data = bytes(self.pix4d_process.readAllStandardError()).decode(errors="replace")
            if data:
                self.frame_log.appendPlainText(data.rstrip())

    def pix4d_finished(self, code, exit_status):
        self.read_pix4d_output()
        self.read_pix4d_error()
        self.frame_log.appendPlainText(f"PIX4D · {'COMPLETE' if code == 0 else f'FAILED ({code})'}")
        self.pix4d_process.deleteLater()
        self.pix4d_process = None
        self.pix4d_button.setEnabled(True)

    def send_jog(self, key):
        dial = self.dials[key]
        if key == "zaber":
            if dial.held:
                target = dial.value() / 10.
                self.zaber_target_active = True
                self.zaber_target_label.setText(f"TARGET · {target:.1f} mm")
                self.bridge.submit("set_zaber_target", target)
        elif dial.held:
            target = round(dial.anchor_position + dial.value())
            self.pine_target_active[key] = True
            self.pine_targets_ui[key] = float(target)
            self.pine_target_labels[key].setText(f"TARGET · {target} raw")
            self.bridge.submit("set_pine_target", key, target)

    @staticmethod
    def set_button_working(button, working, text):
        button.setProperty("working", working)
        button.setText(text)
        button.style().unpolish(button)
        button.style().polish(button)

    def run_reference(self, key, return_home, button):
        if button.property("working"):
            return
        if key == "zaber":
            self.zaber_target_active = False
        token = f"{key}_return" if return_home else key
        self.set_button_working(button, True, "WORKING…")
        button.setEnabled(False)
        future = self.bridge.submit("reference", key, return_home)
        future.add_done_callback(lambda _, result=token: self.bridge.event.emit("reference_done", result))

    def heartbeat(self):
        if self.dials["zaber"].held:
            self.send_jog("zaber")
        if self.frame_time and time.monotonic() - self.frame_time > 2:
            self.camera_status.setText("CAMERA · NO FRAME")
            self.camera.clear()
            self.camera.setText("NO FRAME")

    def release_jogs(self, *_):
        for key, dial in self.dials.items():
            dial.reset()
            if key == "zaber":
                self.release_zaber_target()

    def release_pine_target(self, key):
        if self.pine_target_active[key]:
            target = self.dials[key].anchor_position + self.dials[key].value()
            self.pine_target_labels[key].setText(f"HOLD · {target:.0f} raw")

    def release_zaber_target(self):
        """Keep the last slider setpoint visible and tracked after mouse release."""
        if self.zaber_target_active:
            self.zaber_target_label.setText(f"HOLD · {self.dials['zaber'].value() / 10.:.1f} mm")
        self.bridge.submit("release_zaber_target")

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Type.ApplicationDeactivate:
            self.release_jogs()
        return super().eventFilter(obj, event)

    def stop(self):
        self.loop_demo_active = False
        self.loop_demo_starting = False
        self.loop_demo_button.setText("LOOP DEMO · 300–900 mm")
        self.zaber_target_active = False
        self.pine_target_active = {"pine1": False, "pine2": False}
        for key in self.pine_target_labels:
            self.pine_targets_ui[key] = None
            self.pine_target_labels[key].setText("TARGET · — raw")
        self.release_jogs()
        self.bridge.submit("stop")

    def toggle_tml(self, enabled):
        if enabled and self.tml_speed_slider.value() == 0:
            self.tml_enable_button.blockSignals(True)
            self.tml_enable_button.setChecked(False)
            self.tml_enable_button.blockSignals(False)
            self.tml_state_label.setText("Set a non-zero speed target first")
            return
        self.tml_enable_button.setEnabled(False)
        self.tml_state_label.setText(
            "Starting TML node and enabling drive…" if enabled
            else "Disabling drive and stopping TML node…"
        )
        self.bridge.submit("set_tml_enabled", enabled)

    def update_tml_speed_slider(self, value):
        speed_rpm = value / 10.0
        self.tml_speed_label.setText(f"{speed_rpm:+.1f} rpm")
        self.bridge.submit("set_tml_target_speed", speed_rpm)

    def toggle_loop_demo(self):
        if self.loop_demo_active or self.loop_demo_starting:
            self.stop()
            return
        if any(value <= 0 for value in self.pine_units_per_revolution.values()):
            self.open_settings()
            self.log.appendPlainText("Set PINE raw units per revolution in Settings before starting Loop demo.")
            self.log.show()
            return
        self.speeds["zaber"].setValue(40.)
        self.loop_demo_starting = True
        self.loop_demo_button.setText("STARTING LOOP…")
        future = self.bridge.submit("start_loop_demo", dict(self.pine_units_per_revolution))
        future.add_done_callback(lambda _: self.bridge.event.emit("loop_demo_start_done", None))

    def open_settings(self):
        if getattr(self, "settings_dialog", None) is not None:
            self.settings_dialog.show()
            self.settings_dialog.raise_()
            self.settings_dialog.activateWindow()
            return
        dialog = QDialog(self)
        dialog.setWindowTitle("Connection settings")
        dialog.setMinimumWidth(420)
        layout = QVBoxLayout(dialog)
        form = QFormLayout()
        form.addRow("Zaber USB port", self.usb)
        form.addRow("PINE BLE address", self.ble)
        form.addRow("PINE A port", self.ports[0])
        form.addRow("PINE B port", self.ports[1])
        for key, title in (("pine1", "PINE A raw units / 360°"), ("pine2", "PINE B raw units / 360°")):
            field = QDoubleSpinBox()
            field.setRange(0, 1_000_000_000)
            field.setDecimals(1)
            field.setSingleStep(10)
            field.setValue(self.pine_units_per_revolution[key])
            field.valueChanged.connect(lambda value, k=key: self.pine_units_per_revolution.__setitem__(k, value))
            self.pine_units_fields[key] = field
            form.addRow(title, field)
        layout.addLayout(form)
        calibration_note = QLabel("Required for accurate ±45° Loop demo movement. Enter the measured PINE position-count change for one full output-axis revolution.")
        calibration_note.setWordWrap(True)
        layout.addWidget(calibration_note)
        self.device_details = QLabel(self.format_device_details())
        self.device_details.setWordWrap(True)
        layout.addWidget(self.device_details)
        self.manual_detect = QPushButton("Save & detect")
        self.manual_detect.clicked.connect(self.detect_manually)
        layout.addWidget(self.manual_detect)
        self.settings_dialog = dialog
        dialog.show()

    def format_device_details(self):
        zaber_state = ("HOMING" if self.zaber_homing else "CONNECTED · HOMED" if self.zaber_homed
                       else "CONNECTED · HOME REQUIRED" if "zaber" in self.connected else "DISCONNECTED")
        pine_state = "CONNECTED" if {"pine1", "pine2"}.issubset(self.connected) else "DISCONNECTED"
        return (f"ZABER · {zaber_state} · {self.detected_details.get('zaber') or '—'}\n"
                f"PINE II · {pine_state} · {self.detected_details.get('pine') or '—'}")

    def detect_all(self, automatic=False):
        if self.detection_running:
            return
        if automatic and self.auto_detection_running:
            return
        required = self.required_devices()
        missing = (("pine" in required and not {"pine1", "pine2"}.issubset(self.connected))
                   or ("zaber" in required and "zaber" not in self.connected))
        if automatic and not missing:
            return
        self.release_jogs()
        self.detection_running = True
        self.auto_detection_running = automatic
        self.refresh()
        future = self.bridge.submit("detect", self.usb.text().strip(), self.ble.text().strip(),
                                    *(s.value() for s in self.ports), automatic, required)
        future.add_done_callback(lambda _: self.bridge.event.emit("detection_done", automatic))

    def detect_manually(self):
        self.detect_all(automatic=False)

    def auto_detect_missing(self):
        required = self.required_devices()
        missing_hardware = (("pine" in required and not {"pine1", "pine2"}.issubset(self.connected))
                            or ("zaber" in required and "zaber" not in self.connected))
        if missing_hardware and not self.busy and not self.detection_running:
            self.detect_all(automatic=True)

    def required_devices(self):
        required = set()
        if self.require_pine.isChecked():
            required.add("pine")
        if self.require_zaber.isChecked():
            required.add("zaber")
        if self.require_iphone.isChecked():
            required.add("iphone")
        return required

    def device_requirements_changed(self, *_):
        self.refresh()
        QTimer.singleShot(0, self.auto_detect_missing)

    def start_recording(self):
        self.release_jogs()
        if self.manual_pass_completed >= self.pass_count.value():
            self.manual_pass_completed = 0
            self.update_pass_status()
        config = {key: field.value() for key, field in self.fields.items()}
        config.update(start_current=self.start_current.isChecked(), output=self.output.text().strip(),
                      pass_count=self.pass_count.value(),
                      pass_spacing_mm=self.pass_spacing.value(),
                      require_pine=self.require_pine.isChecked())
        self.progress.setValue(0)
        self.bridge.submit("record", config)

    def update_pass_status(self, *_):
        total = self.pass_count.value()
        if self.manual_pass_completed >= total:
            self.pass_status.setText(f"ALL {total} PASSES COMPLETE")
        elif self.manual_pass_completed:
            self.pass_status.setText(
                f"MOVE {self.pass_spacing.value():+.1f} MM · PASS "
                f"{self.manual_pass_completed + 1} / {total}"
            )
        else:
            self.pass_status.setText("PASS 1 / %d READY" % total)

    def reset_pass_set(self):
        self.bridge.submit("reset_manual_passes")
        self.manual_pass_completed = 0
        self.update_pass_status()

    def refresh(self):
        for key, box in self.axis_boxes.items():
            available = key in self.connected and not self.busy and not self.detection_running
            box.setEnabled(available)
            self.dials[key].setEnabled(available and (key != "zaber" or self.zaber_homed))
            self.speeds[key].setEnabled(available)
        for token, button in self.reference_buttons.items():
            key = token.removesuffix("_return")
            button.setEnabled(key in self.connected and not self.busy and not self.detection_running
                              and not button.property("working"))
        scan_devices_ready = (self.phone and "zaber" in self.connected and self.zaber_homed
                              and (not self.require_pine.isChecked()
                                   or {"pine1", "pine2"}.issubset(self.connected)))
        self.record.setText("SCANNING…" if self.scan_active else "SCAN")
        self.record.setEnabled(scan_devices_ready and not self.busy and not self.detection_running
                               and not self.scan_active)
        self.reset_passes_button.setEnabled(not self.busy and not self.detection_running)
        for widget in (self.camera_device, self.camera_resolution, self.focus_lock, self.focus_position,
                       self.exposure_lock, self.iso, self.shutter, self.exposure_bias,
                       self.white_balance_lock, self.photogrammetry, self.unlock_camera):
            widget.setEnabled(self.phone and not self.busy)
        self.detect.setEnabled(not self.busy and not self.detection_running)
        loop_ready = {"pine1", "pine2", "zaber"}.issubset(self.connected) and self.zaber_homed
        self.loop_demo_button.setEnabled(self.loop_demo_active or self.loop_demo_starting or
                                         (loop_ready and not self.busy and not self.detection_running))
        self.loop_demo_button.setText("STOP LOOP DEMO" if self.loop_demo_active else
            "STARTING LOOP…" if self.loop_demo_starting else "LOOP DEMO · 300–900 mm")
        self.tml_speed_slider.setEnabled(not self.busy)
        self.tml_enable_button.setEnabled(
            not self.busy or self.tml_enabled
        )
        self._set_status_badge(self.pine_status, "PINE II", {"pine1", "pine2"}.issubset(self.connected))
        zaber_state = ("HOMING" if self.zaber_homing else "CONNECTED" if self.zaber_homed
                       else "HOME REQUIRED" if "zaber" in self.connected else "DISCONNECTED")
        self._set_status_badge(self.zaber_status, "ZABER", zaber_state)
        self._set_status_badge(self.iphone_status, "iPHONE", self.phone)
        if hasattr(self, "device_details"):
            self.device_details.setText(self.format_device_details())
        self.phone_connect.setEnabled(self.phone or self.station_ready)
        self.phone_connect.setText("Connected" if self.phone else "Connect")
        self.phone_connect.setStyleSheet("background: #2476c7; color: white;" if self.phone else "background: #28a66a; color: white;" if self.station_ready else "background: #39414c; color: #89929e;")

    @staticmethod
    def _set_status_badge(label, name, state):
        if isinstance(state, bool):
            state = "CONNECTED" if state else "DISCONNECTED"
        color = "#16834b" if state == "CONNECTED" else "#d98b00" if state in {"HOMING", "HOME REQUIRED"} else "#DB000D"
        label.setText(f"● {name} · {state}")
        label.setStyleSheet(f"color: {color}; font-weight: 700; padding: 4px 8px")

    def send_camera_setting(self, key, value):
        if value is not None and self.phone:
            self.bridge.submit("set_camera_setting", {key: value})

    def update_camera_state(self, state):
        def refill(combo, choices, selected):
            combo.blockSignals(True)
            combo.clear()
            for item in choices:
                combo.addItem(item.get("name", item.get("label", item["id"])), item["id"])
            index = combo.findData(selected)
            if index >= 0: combo.setCurrentIndex(index)
            combo.blockSignals(False)
        refill(self.camera_device, state.get("camera_options", []), state.get("camera_id"))
        refill(self.camera_resolution, state.get("resolution_options", []), state.get("resolution_id"))
        for widget, value in ((self.focus_lock, state.get("focus_locked", False)),
                              (self.exposure_lock, state.get("exposure_locked", False)),
                              (self.white_balance_lock, state.get("white_balance_locked", False))):
            widget.blockSignals(True); widget.setChecked(bool(value)); widget.blockSignals(False)
        for widget, key, lo, hi in ((self.focus_position, "focus_position", 0, 1),
                (self.iso, "iso", "iso_min", "iso_max"),
                (self.shutter, "shutter_seconds", "shutter_min", "shutter_max"),
                (self.exposure_bias, "exposure_bias", "bias_min", "bias_max")):
            minimum = state[lo] if isinstance(lo, str) else lo
            maximum = state[hi] if isinstance(hi, str) else hi
            widget.blockSignals(True); widget.setRange(float(minimum), float(maximum))
            widget.setValue(float(state.get(key, minimum))); widget.blockSignals(False)
        self.camera_status.setText(
            f"CAMERA · live · PHOTO {state.get('resolution_id', '—')} · PC FEED UP TO 20 FPS")
        self.camera_settings_status.setText(
            f"CAMERA · {state.get('camera_state', 'unknown')} · "
            f"FOCUS {'LOCKED' if state.get('pass_locked') else 'AVAILABLE'} · "
            f"ISO {'MANUAL' if state.get('manual_exposure_supported') else 'AUTO'}")
        self.focus_position.setEnabled(self.phone and state.get("manual_focus_supported", False) and not state.get("pass_locked", False))
        self.iso.setEnabled(self.phone and state.get("manual_exposure_supported", False) and not state.get("pass_locked", False))
        self.shutter.setEnabled(self.phone and state.get("manual_exposure_supported", False) and not state.get("pass_locked", False))
        self.exposure_bias.setEnabled(self.phone and not state.get("exposure_locked", False) and not state.get("pass_locked", False))

    def on_event(self, kind, value):
        if getattr(self, "closing", False) and kind != "status":
            return
        if kind == "status":
            self.log.appendPlainText(value)
            self.log.show()
        elif kind == "tml_link":
            self.tml_available = bool(value)
            self.tml_state_label.setText(
                "DEMO · simulated TML, no hardware" if self.demo_mode else
                "TML ROS node ready · motor disabled" if self.tml_available else
                "TML ROS node not connected"
            )
            self.refresh()
        elif kind == "tml_control":
            self.tml_enabled = bool(value.get("enabled"))
            self.tml_enable_button.blockSignals(True)
            self.tml_enable_button.setChecked(self.tml_enabled)
            self.tml_enable_button.blockSignals(False)
            if value.get("error"):
                self.tml_state_label.setText(f"TML error · {value['error']}")
            else:
                self.tml_state_label.setText(value.get("message", "TML ready"))
            if not self.tml_enabled:
                self.tml_speed_slider.blockSignals(True)
                self.tml_speed_slider.setValue(0)
                self.tml_speed_slider.blockSignals(False)
                self.tml_speed_label.setText("0.0 rpm")
            self.refresh()
        elif kind == "tml_process":
            self.tml_state_label.setText(value.get("message", "TML process state changed"))
            self.refresh()
        elif kind == "tml_log":
            self.tml_log.appendPlainText(str(value))
        elif kind == "tml_telemetry":
            speed = value.get("speed_rpm")
            current = value.get("motor_current_a")
            command = value.get("current_command_a")
            speed_text = "—" if speed is None else f"{speed:+.2f}"
            current_text = "—" if current is None else f"{current:.3f}"
            command_text = "—" if command is None else f"{command:.3f}"
            self.tml_telemetry_label.setText(
                f"Speed {speed_text} rpm · I {current_text} A · cmd {command_text} A"
            )
        elif kind == "capture_missing":
            missing_log = f"PHOTO MISSING · {value['capture_id']} · {value['reason']}"
            self.frame_log.appendPlainText(missing_log)
            self.log.appendPlainText(missing_log)
            self.log.show()
            answer = QMessageBox.question(
                self, "Photo not received",
                f"Photo at {value['target_mm']:.3f} mm was not received.\n\n"
                f"Retry this photo with a {value['timeout_s']:.0f} s timeout?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            retry = answer == QMessageBox.StandardButton.Yes
            self.frame_log.appendPlainText("PHOTO RETRY · YES" if retry else "PHOTO SKIPPED · NO")
            self.bridge.submit("resolve_capture_retry", value["capture_id"], retry)
        elif kind == "pass_complete":
            self.manual_pass_completed = value["completed"]
            self.update_pass_status()
            if value["all_complete"]:
                self.pass_status.setText(f"ALL {value['total']} PASSES COMPLETE")
            message = (f"PASS {value['completed']}/{value['total']} COMPLETE · "
                       f"X OFFSET {value['offset_mm']:.1f} MM · {value['directory']}")
            self.log.appendPlainText(message)
            self.frame_log.appendPlainText(message)
            if not value["all_complete"]:
                QMessageBox.information(
                    self, "Vertical pass complete",
                    f"Move the horizontal carriage by {self.pass_spacing.value():.1f} mm, "
                    f"then click OK to continue with pass {value['completed'] + 1}/{value['total']}."
                )
                self.bridge.submit("continue_passes")
        elif kind == "session_started":
            session_dir = Path(value["directory"])
            self.frame_session.setText(str(session_dir))
            self.pre_board.widget().set_paths([])
            self.post_board.widget().set_paths([])
            self.frame_inspector.clear()
            self.inspector_title.setText("Waiting for original frames")
            self.frame_display.setCurrentIndex(0)
            self.pix4d_button.setEnabled(False)
            self.frame_log.appendPlainText(f"ORIGINAL FRAMES · {session_dir}")
        elif kind == "capture_saved":
            image_path = Path(value["image_path"])
            board = self.pre_board.widget()
            if image_path not in board.paths:
                board.append_path(image_path)
                self.select_frame(str(image_path))
            self.frame_session.setText(str(image_path.parent.parent))
            self.frame_display.setCurrentIndex(0)
            self.frame_log.appendPlainText(f"ORIGINAL · {image_path.name}")
            self.log.appendPlainText(f"ORIGINAL SAVED · {image_path.name}")
        elif kind == "station_ready":
            self.station_ready = bool(value)
            self.refresh()
        elif kind == "connected":
            self.connected = set(value)
            self.refresh()
        elif kind == "busy":
            self.busy = value
            self.release_jogs()
            self.refresh()
        elif kind == "scan_state":
            self.scan_active = bool(value)
            self.refresh()
        elif kind == "zaber_travel":
            travel_mm = max(.1, float(value))
            self.dials["zaber"].set_travel_mm(travel_mm)
            self.zaber_max_label.setText(f"{travel_mm:.1f} mm")
            for key in ("start", "end"):
                field = self.fields[key]
                field.setRange(0, travel_mm)
                if field.value() > travel_mm:
                    field.setValue(travel_mm)
        elif kind == "phone":
            self.phone = value
            if value:
                self.camera.clear()
                self.camera.setText("Waiting for camera feed…")
                self.camera_status.setText("CAMERA · waiting for frames")
            else:
                self.camera.clear()
                self.camera.setText("iPhone disconnected")
                self.camera_status.setText("CAMERA · disconnected")
                self.frame_time = 0
            self.refresh()
        elif kind == "positions":
            for key, position in value.items():
                self.positions[key] = position
                self.labels[key].setText(f"{position:.3f} mm" if key == "zaber" else f"{position:.0f} raw units")
                if key in self.pine_target_active:
                    target = self.pine_targets_ui[key]
                    if self.pine_target_active[key] and target is not None:
                        self.pine_target_labels[key].setText(f"HOLD · {target:.0f} raw")
                    elif not self.pine_target_active[key]:
                        self.pine_target_labels[key].setText("TARGET · — raw")
            slider = self.dials["zaber"]
            if self.zaber_target_active:
                self.zaber_target_label.setText(f"HOLD · {slider.value() / 10.:.1f} mm")
            else:
                slider.blockSignals(True)
                slider.setValue(round(value["zaber"] * 10))
                slider.blockSignals(False)
                self.zaber_target_label.setText(f"POSITION · {value['zaber']:.1f} mm")
        elif kind == "preview":
            pixmap = QPixmap()
            if pixmap.loadFromData(value, "JPEG"):
                # Keep landscape 4:3 while matching the requested upside-down mount.
                pixmap = pixmap.transformed(QTransform().rotate(180),
                                            Qt.TransformationMode.SmoothTransformation)
                self.camera.setPixmap(pixmap.scaled(self.camera.size(), Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))
                self.frame_time = time.monotonic()
                self.camera_status.setText("CAMERA · live")
        elif kind == "camera_state":
            self.update_camera_state(value)
        elif kind == "progress":
            self.progress.setRange(0, value[1])
            self.progress.setValue(value[0])
        elif kind == "detection_done":
            self.detection_running = False
            if value:
                self.auto_detection_running = False
            self.refresh()
        elif kind == "connection_details":
            self.detected_details = value
            if hasattr(self, "device_details"):
                self.device_details.setText(self.format_device_details())
        elif kind == "pine_target":
            key, target = value["key"], float(value["target"])
            self.pine_targets_ui[key] = target
            self.pine_target_active[key] = True
            self.pine_target_labels[key].setText(f"HOLD · {target:.0f} raw")
        elif kind == "loop_demo":
            self.loop_demo_active = bool(value)
            self.loop_demo_starting = False
            self.refresh()
        elif kind == "loop_demo_starting":
            self.loop_demo_starting = bool(value)
            self.refresh()
        elif kind == "loop_demo_start_done":
            self.loop_demo_starting = False
            self.refresh()
        elif kind == "zaber_homing":
            self.zaber_homing = bool(value)
            if self.zaber_homing:
                self.zaber_target_active = False
            self.set_button_working(
                self.zaber_home_button, self.zaber_homing,
                "HOMING…" if self.zaber_homing else self.reference_button_text["zaber"])
            self.refresh()
        elif kind == "zaber_homed":
            self.zaber_homed = bool(value)
            self.refresh()
        elif kind == "reference_done":
            button = self.reference_buttons.get(value)
            if button is not None:
                self.set_button_working(button, False, self.reference_button_text[value])
            key = value.removesuffix("_return")
            if key in self.pine_target_active:
                self.dials[key].blockSignals(True)
                self.dials[key].setValue(0)
                self.dials[key].blockSignals(False)
            self.refresh()

    def closeEvent(self, event):
        if getattr(self, "inpaint_thread", None) is not None and self.inpaint_thread.isRunning():
            self.frame_log.appendPlainText("MVI · wait for processing to finish before closing the station")
            event.ignore()
            return
        if getattr(self, "pix4d_process", None) is not None:
            self.frame_log.appendPlainText("PIX4D · wait for processing to finish before closing the station")
            event.ignore()
            return
        if getattr(self, "shutdown_complete", False):
            event.accept()
            return
        if getattr(self, "closing", False):
            event.ignore()
            return
        self.closing = True
        self.timer.stop()
        self.auto_detect_timer.stop()
        self.release_jogs()
        self.setEnabled(False)
        self.log.appendPlainText("STOP · CLOSING CONNECTIONS")
        self.log.show()
        self.bridge.event.connect(self.finish_close)
        future = self.bridge.submit("close")
        future.add_done_callback(lambda _: self.bridge.event.emit("shutdown", None))
        event.ignore()

    def finish_close(self, kind, _):
        if kind == "shutdown":
            self.shutdown_complete = True
            QApplication.instance().removeEventFilter(self)
            self.bridge.loop.call_soon_threadsafe(self.bridge.loop.stop)
            self.close()
            QApplication.instance().quit()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    if sys.version_info < (3, 11):
        parser.error("The control station requires Python 3.11 or newer")
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setStyleSheet("""
        QWidget { background: #ffffff; color: #000000; font-family: Helvetica, Arial, sans-serif; }
        QPushButton, QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
            padding: 7px; border: 1px solid #d7d7d7; border-radius: 5px; background: #fff;
        }
        QPushButton { color: #DB000D; font-weight: bold; }
        QPushButton:hover:!disabled { background: #fff1f2; border-color: #DB000D; }
        QPushButton:disabled { color: #999999; background: #f2f2f2; }
        QPushButton:pressed, QPushButton[working="true"] {
            background: #DB000D; color: #ffffff; border-color: #a9000a;
        }
        QPushButton:disabled[working="true"] { color: #ffffff; background: #DB000D; border-color: #a9000a; }
        QToolButton:hover:!disabled, QToolButton:pressed { background: #fff1f2; color: #DB000D; }
        QDial[jogging="true"] { background: #fff1f2; border: 2px solid #DB000D; border-radius: 72px; }
        QSlider[jogging="true"] { background: #fff1f2; }
        QGroupBox { padding-top: 20px; font-weight: bold; border: 1px solid #e5e5e5; border-radius: 8px; margin-top: 8px; }
        QTabBar::tab { padding: 12px; color: #333333; }
        QTabBar::tab:selected { color: #DB000D; border-bottom: 3px solid #DB000D; }
    """)
    bridge = Bridge(args)
    bridge.ready.wait(10)
    if not bridge.ready.is_set() or hasattr(bridge, "error"):
        print(getattr(bridge, "error", "Backend startup timed out"), file=sys.stderr)
        return 1
    window = Window(bridge, args)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
