"""Map Viewer & Editor for saved Webots mission data.

Install: python -m pip install numpy PySide6-Essentials "pyqtgraph==0.13.7"
Run: python map_view_editor.py [path/to/survey.json] [--facility path/to/facility-log]

The folder containing survey.json may also contain motion.csv, perception.json,
human_regions.json and encounters.sqlite. An optional occupancy_evidence.json
with matching time_s, origin_m, resolution_m, width and height can provide the
signed evidence array. Edits are written to offline_stations.json beside the
survey. This script is independent of the Webots controllers.
"""

import argparse
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
import sqlite3
import subprocess
import sys
from tempfile import NamedTemporaryFile

import numpy as np
from PySide6 import QtCore as C, QtGui as G, QtWidgets as Q
import pyqtgraph as pg




def cell(snapshot, point):
    return tuple(math.floor((v - o) / snapshot["resolution_m"]) for v, o in zip(point, snapshot["origin_m"]))

def free(snapshot, point):
    if snapshot is None:
        return False
    x, y = cell(snapshot, point)
    return 0 <= x < snapshot["width"] and 0 <= y < snapshot["height"] and 0 <= snapshot["grid"][y][x] < 50


def load_occupancy_evidence(path, snapshot, grid):
    if not path.is_file():
        return None
    source = json.loads(path.read_text(encoding="utf-8"))
    fields = ("time_s", "origin_m", "resolution_m", "width", "height")
    if any(source.get(key) != snapshot[key] for key in fields):
        return None
    evidence = np.asarray(source["evidence"])
    if evidence.shape != grid.shape or evidence.dtype.kind not in "iu":
        raise ValueError("Occupancy evidence must be a signed score grid matching the survey.")
    if (np.any(evidence < -8) or np.any(evidence > 8)
            or not np.array_equal(evidence > 0, grid >= 50)
            or not np.array_equal(evidence < 0, (grid >= 0) & (grid < 50))):
        raise ValueError("Occupancy scores do not match the saved survey.")
    return evidence

def station(kind, position, yaw=0):
    return dict(type=kind, position_m=list(position), yaw_rad=yaw, width_m=1.5, height_m=1.2)

def load_stations(facility, path):
    if path.is_file():
        return json.loads(path.read_text(encoding="utf-8"))["stations"]
    if not facility:
        return {}
    cfg = json.loads((facility / "run.json").read_text(encoding="utf-8"))["scenario"]
    dispatch = cfg["dispatch"]
    result = {f"P{i:02}": station("Pickup", (dispatch["x"], y), math.pi)
              for i, y in enumerate(dispatch["lanes_y"], 1)}
    result.update({dock["id"]: station("Drop-off", dock["at"], math.pi if dock["entry"] == 1 else 0)
                   for dock in cfg["docks"]})
    return result

def load_human_samples(mission):
    database = mission / "encounters.sqlite"
    if database.is_file():
        with sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True) as connection:
            rows = connection.execute(
                "SELECT position, COUNT(*) FROM events WHERE type = ? GROUP BY position",
                ("HUMAN_DETECTED",),
            ).fetchall()
        cells = [(json.loads(encoded), count) for encoded, count in rows]
        samples = [(point["x"], point["y"], count) for point, count in cells]
    else:
        report = mission / "human_regions.json"
        if not report.is_file():
            return []
        regions = json.loads(report.read_text(encoding="utf-8"))["regions"]
        samples = [(*region["position"], region["detections"]) for region in regions]

    if not samples:
        return []
    coordinates = json.loads((mission / "perception.json").read_text(encoding="utf-8"))
    ox, oy = coordinates["origin_cell"]
    pitch = coordinates["resolution_m"]
    return [((ox + x + .5) * pitch, (oy + y + .5) * pitch, count) for x, y, count in samples]

def human_detection_density(extent, samples, sigma):
    """Estimate the distribution of recorded detections in warehouse metres."""
    import numpy as np

    left, right, bottom, top = extent
    nx = max(1, round((right - left) / .08))
    ny = max(1, round((top - bottom) / .08))
    xs = left + (np.arange(nx) + .5) * (right - left) / nx
    ys = bottom + (np.arange(ny) + .5) * (top - bottom) / ny
    density = np.zeros((ny, nx))
    variance = sigma ** 2
    for x, y, count in samples:
        squared_distance = (xs[None, :] - x) ** 2 + (ys[:, None] - y) ** 2
        density += count * np.exp(-squared_distance / (2 * variance))
    return density / (2 * np.pi * variance * sum(count for _, _, count in samples))


class MapViewerEditor(Q.QMainWindow):
    def __init__(self, survey=None, facility=None, live=False):
        super().__init__()
        self.snapshot = None
        self.live, self.live_path, self.command_mode = live, None, None
        self.live_stamp = None
        self.saved, self.draft = {}, {}
        self.selected = self.roi = self.placing = self.station_file = None
        self.grid = self.evidence = None
        self.markers = []
        self.spill_items = {}
        self.setWindowTitle("Map Viewer & Editor")
        self.resize(1240, 780)
        self.setMinimumSize(930, 620)
        self.build()
        if survey is not None:
            self.open_map(survey, facility)
        if self.live:
            self.refresh_timer = C.QTimer(self)
            self.refresh_timer.timeout.connect(self.refresh_map)
            self.refresh_timer.start(1200)

    def build(self):
        shell = Q.QWidget()
        self.setCentralWidget(shell)
        root = Q.QVBoxLayout(shell)
        root.setContentsMargins(16, 14, 16, 14)
        heading = Q.QHBoxLayout()
        root.addLayout(heading)
        title = Q.QLabel("Map Viewer & Editor")
        title.setObjectName("title")
        heading.addWidget(title, 1)
        self.button(heading, "Open Map", self.choose_map)
        body = Q.QHBoxLayout()
        root.addLayout(body, 1)
        left, right = Q.QVBoxLayout(), Q.QVBoxLayout()
        body.addLayout(left, 7)
        body.addLayout(right, 3)
        toolbar = Q.QHBoxLayout()
        left.addLayout(toolbar)
        if self.live:
            commands = Q.QHBoxLayout()
            left.addLayout(commands)
            self.button(commands,"Copy Explore Command",lambda: self.pick_command("explore"))
            self.button(commands,"Copy Find Station Command",lambda: self.pick_command("find"))
            self.button(commands,"Copy Transport Command",self.copy_transport)
            self.button(commands,"Mark Door",lambda: self.pick_command("door"))
            commands.addStretch()
        self.layers = {}
        for label in ("Occupancy Grid", "Spills", "Human Density", "Robot Trail", "Stations"):
            control = Q.QCheckBox(label)
            control.setChecked(True)
            control.toggled.connect(self.apply_layers)
            self.layers[label] = control
            toolbar.addWidget(control)
        toolbar.addStretch()
        self.button(toolbar, "Fit Map", self.fit_map)
        self.plot = pg.PlotWidget(background="#edf1f6")
        self.view = self.plot.getViewBox()
        self.view.setAspectLocked()
        self.view.setMouseMode(pg.ViewBox.PanMode)
        self.view.disableAutoRange()
        self.plot.setMenuEnabled(False)
        self.plot.hideButtons()
        self.plot.setLabel("bottom", "X", units="m")
        self.plot.setLabel("left", "Y", units="m")
        for axis in ("bottom", "left"):
            self.plot.getAxis(axis).setTextPen("#34465c")
        self.plot.showGrid(x=True, y=True, alpha=.18)
        self.plot.scene().sigMouseClicked.connect(self.map_click)
        left.addWidget(self.plot, 1)
        self.grid_image = pg.ImageItem(axisOrder="row-major")
        self.heat_image = pg.ImageItem(axisOrder="row-major")
        self.trail = pg.PlotDataItem(pen=pg.mkPen("#b4573e", width=2))
        for z, item in enumerate((self.grid_image, self.heat_image, self.trail)):
            item.setZValue(z)
            self.plot.addItem(item)
        evidence_controls = Q.QHBoxLayout()
        left.addLayout(evidence_controls)
        evidence_title = Q.QLabel("Min. Occupancy Evidence")
        evidence_controls.addWidget(evidence_title)
        self.evidence_slider = Q.QSlider(C.Qt.Orientation.Horizontal)
        self.evidence_slider.setRange(1, 8)
        self.evidence_slider.setEnabled(False)
        self.evidence_slider.setToolTip("Hide occupied cells below this evidence score. The raw map remains in use for placement.")
        self.evidence_slider.valueChanged.connect(self.update_occupancy)
        evidence_controls.addWidget(self.evidence_slider, 1)
        self.evidence_label = Q.QLabel("No evidence scores")
        evidence_controls.addWidget(self.evidence_label)
        # Evidence scores are optional and the live mapper does not export them.
        for widget in (evidence_title, self.evidence_slider, self.evidence_label):
            widget.hide()
        left.addWidget(Q.QLabel("White: free   |   Dark: occupied   |   Gray: unknown   |   Orange: reported spill   |   Blue: human density"))
        self.map_info = Q.QLabel("Open a saved survey.json to begin.")
        self.map_info.setWordWrap(True)
        left.addWidget(self.map_info)

        self.pages = Q.QStackedWidget()
        right.addWidget(self.pages)
        self.make_editor()
        self.pages.setEnabled(False)
        self.feedback = Q.QLabel()
        self.feedback.setWordWrap(True)
        right.addWidget(self.feedback)
        actions = Q.QHBoxLayout()
        right.addLayout(actions)
        self.button(actions, "Revert Draft", self.revert)
        self.save_button = self.button(actions, "Save Stations", self.save)
        self.save_button.setObjectName("primary")
        note = Q.QLabel("Edits are saved to a separate local station layout.")
        note.setWordWrap(True)
        right.addWidget(note)
        right.addStretch()
        escape = G.QShortcut(G.QKeySequence("Escape"), self)
        escape.activated.connect(self.revert)
        self.setStyleSheet("""
            QMainWindow { background: #f7f9fc; }
            QLabel { color: #24344a; }
            #title { font-size: 24px; font-weight: 700; }
            QGroupBox { font-weight: 600; border: 1px solid #d1dbe8; border-radius: 6px;
                        margin-top: 9px; padding-top: 12px; background: white; }
            QGroupBox::title { subcontrol-origin: margin; left: 9px; padding: 0 4px; }
            QPushButton { padding: 6px 9px; min-height: 19px; }
            QPushButton#primary { background: #166c60; color: white; font-weight: 650; border-radius: 4px; }
            QPushButton#primary:disabled { background: #e1e6ed; color: #627083; }
            QComboBox, QDoubleSpinBox, QLineEdit { min-height: 23px; }
        """)
        self.sync_fields()
        self.sync()

    def choose_map(self):
        if self.saved != self.draft and Q.QMessageBox.question(
                self, "Discard Draft?", "Discard unsaved station changes?") != Q.QMessageBox.StandardButton.Yes:
            return
        path, _ = Q.QFileDialog.getOpenFileName(self, "Open Map", "", "Webots Survey (survey.json);;JSON (*.json)")
        if path:
            self.open_map(Path(path))

    def open_map(self, path, facility=None):
        path = (path / "survey.json" if path.is_dir() else path).resolve()
        mission = path.parent
        target = mission / "offline_stations.json"
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            grid = np.asarray(data["grid"])
            if grid.shape != (data["height"], data["width"]) or data["resolution_m"] <= 0:
                raise ValueError("The survey grid has invalid dimensions or resolution.")
            evidence = load_occupancy_evidence(mission / "occupancy_evidence.json", data, grid)
            if facility is None:
                possible = list((mission.parent.parent / "final").glob("*/run.json"))
                facility = possible[0].parent if len(possible) == 1 else None
            if self.live and "discovered_stations" in data:
                saved = self.observed_stations(data)
            else:
                saved = load_stations(facility, target)
            samples = load_human_samples(mission)
            motion = mission / "motion.csv"
            trail = []
            if motion.is_file():
                with motion.open(encoding="utf-8", newline="") as stream:
                    trail = [(float(row["x_est_m"]), float(row["y_est_m"])) for row in csv.DictReader(stream)
                             if float(row["time_s"]) <= data["time_s"]]
        except (OSError, ValueError, KeyError, TypeError, sqlite3.Error) as exc:
            self.feedback.setText(f"Could not open map: {exc}")
            return
        self.live_path = path if self.live else None
        self.snapshot, self.station_file = data, target
        self.grid, self.evidence = grid, evidence
        self.saved, self.draft = saved, deepcopy(saved)
        self.pages.setEnabled(True)
        x, y, w, h = self.extent()
        self.update_occupancy()
        self.update_spills()
        self.heat_image.clear()
        if samples:
            density = human_detection_density((x, x+w, y, y+h), samples, .65)
            peak = density.max()
            if peak > 0:
                image = np.empty((*density.shape, 4), dtype=np.uint8)
                image[..., :3] = [19, 101, 182]
                image[..., 3] = np.rint(225 * (density / peak) ** .65)
                self.heat_image.setImage(image, autoLevels=False)
                self.heat_image.setRect(C.QRectF(x, y, w, h))
        if trail:
            self.trail.setData(*zip(*trail))
        else:
            self.trail.setData([], [])
        self.station_choices(None)
        self.fit_map()
        self.map_info.setText(f"Map at {data['time_s']:.1f} sim s  |  {np.count_nonzero(grid >= 0):,} observed cells"
                              f"  |  {sum(n for _, _, n in samples)} human detections")
        self.feedback.setText("Add a station on a free cell, or select an existing station.")

    @staticmethod
    def observed_stations(data):
        return {key: station(entry["type"],entry["position_m"],entry["yaw_rad"])
                for key,entry in data.get("discovered_stations",{}).items()}

    def refresh_map(self):
        if not self.live_path:
            return
        try:
            stamp = self.live_path.stat().st_mtime_ns
            if stamp == self.live_stamp:
                return
            data = json.loads(self.live_path.read_text(encoding="utf-8"))
            grid = np.asarray(data["grid"])
            if grid.shape != (data["height"], data["width"]):
                return
            evidence = load_occupancy_evidence(self.live_path.with_name("occupancy_evidence.json"),data,grid)
        except (OSError, ValueError, KeyError):
            return
        self.live_stamp, self.snapshot = stamp, data
        self.grid, self.evidence = grid, evidence
        self.update_occupancy()
        self.update_spills()
        try:
            with self.live_path.with_name("motion.csv").open(encoding="utf-8",newline="") as stream:
                trail = [(float(row["x_est_m"]),float(row["y_est_m"])) for row in csv.DictReader(stream)
                         if row["x_est_m"] is not None and row["y_est_m"] is not None]
            if trail:
                self.trail.setData(*zip(*trail))
        except (OSError, ValueError, KeyError):
            pass
        observed = self.observed_stations(data)
        if observed != self.saved and self.saved == self.draft and not self.placing:
            selected = self.selected
            self.saved, self.draft = observed, deepcopy(observed)
            self.station_choices(selected if selected in observed else None)
        self.map_info.setText(f"Live map at {data['time_s']:.1f} sim s  |  {np.count_nonzero(grid >= 0):,} observed cells")

    def pick_command(self, kind):
        self.command_mode = kind
        self.feedback.setText("Click the doorway to copy its coordinates." if kind == "door"
                              else "Click the map to copy a command for this area.")

    def copy_command(self, *tokens):
        if not self.live_path:
            return
        tool = Path(__file__).with_name("warehouse_operator.py").resolve()
        command = subprocess.list2cmdline(["python", str(tool), "--session", str(self.live_path.parent), *tokens])
        Q.QApplication.clipboard().setText(command)
        self.feedback.setText("Command copied. Paste it into PowerShell or Command Prompt.")

    def copy_transport(self):
        stations = self.snapshot.get("discovered_stations",{}) if self.snapshot else {}
        pickups = [key for key,station_data in stations.items() if station_data["type"] == "Pickup"]
        drops = [key for key,station_data in stations.items() if station_data["type"] == "Drop-off"]
        if not pickups or not drops:
            self.feedback.setText("Discover a pickup and a drop-off station first.")
            return
        pickup, ok = Q.QInputDialog.getItem(self,"Transport","Pickup",sorted(pickups),editable=False)
        if not ok:
            return
        drop, ok = Q.QInputDialog.getItem(self,"Transport","Drop-off",sorted(drops),editable=False)
        if ok:
            self.copy_command(pickup,"to",drop)

    def update_occupancy(self):
        if self.grid is None:
            return
        cutoff = self.evidence_slider.value()
        available = self.evidence is not None
        self.evidence_slider.setEnabled(available and self.layers["Occupancy Grid"].isChecked())
        occupied = self.grid >= 50
        hidden = occupied & (self.evidence < cutoff) if available else np.zeros_like(occupied)
        if available:
            self.evidence_label.setText(f"{cutoff}/8  |  {np.count_nonzero(hidden):,} hidden")
        else:
            self.evidence_label.setText("No evidence scores")
        palette = np.array([[173, 185, 201], [250, 252, 255], [44, 59, 79]], dtype=np.uint8)
        self.grid_image.setImage(palette[np.where((self.grid < 0) | hidden, 0,
                                                 np.where(occupied, 2, 1))], autoLevels=False)
        self.grid_image.setRect(C.QRectF(*self.extent()))

    def update_spills(self):
        spills = {spill["id"]: spill for spill in self.snapshot.get("reported_spills", [])}
        for ident in self.spill_items.keys() - spills.keys():
            self.plot.removeItem(self.spill_items.pop(ident))
        for ident,spill in spills.items():
            item = self.spill_items.get(ident)
            if item is None:
                item = Q.QGraphicsRectItem()
                item.setPen(pg.mkPen("#b45309", width=2))
                item.setBrush(G.QColor(251,146,60,110))
                item.setToolTip(f"Reported spill: {ident}")
                item.setZValue(1.5)
                self.plot.addItem(item,ignoreBounds=True)
                self.spill_items[ident] = item
            x,y = spill["center"]
            w,h = spill["size"]
            item.setRect(x-w/2,y-h/2,w,h)
            item.setVisible(self.layers["Spills"].isChecked())

    def apply_layers(self):
        for name, items in (("Occupancy Grid", [self.grid_image]), ("Human Density", [self.heat_image]),
                            ("Robot Trail", [self.trail]), ("Stations", self.markers), ("Spills", self.spill_items.values())):
            for item in items:
                item.setVisible(self.layers[name].isChecked())
        if self.roi is not None:
            self.roi.setVisible(self.layers["Stations"].isChecked())
        self.evidence_slider.setEnabled(self.evidence is not None and self.layers["Occupancy Grid"].isChecked())

    def map_click(self, event):
        if self.snapshot is None or event.button() != C.Qt.MouseButton.LeftButton:
            return
        scene = event.scenePos()
        if not self.view.sceneBoundingRect().contains(scene):
            return
        mapped = self.view.mapSceneToView(scene)
        point = (mapped.x(), mapped.y())
        if self.command_mode:
            kind, self.command_mode = self.command_mode, None
            tokens = [kind]
            if kind == "find":
                label, ok = Q.QInputDialog.getText(self,"Find Station","Marker ID, e.g. D03")
                if not ok or not label.strip():
                    return
                tokens.append(label.strip().upper())
            self.copy_command(*tokens,*(f"{value:.2f}" for value in point))
            return
        if not self.placing:
            if name := self.nearby_station(scene):
                self.station_list.setCurrentText(name)
            return
        if self.grid_snap.isChecked():
            point = tuple(round(value*2)/2 for value in point)
        if not free(self.snapshot, point):
            self.feedback.setText("Choose a known free cell.")
            return
        index = 1
        while f"{self.placing} {index}" in self.draft:
            index += 1
        name = f"{self.placing} {index}"
        self.draft[name] = station(self.placing, point)
        self.station_choices(name)
        self.feedback.setText("Drag the station frame or enter exact dimensions and heading.")

    def sync(self):
        issue = self.station_error()
        self.save_button.setEnabled(self.saved != self.draft and not issue and not self.placing)
        if issue:
            self.feedback.setText(issue)
        elif "must be placed" in self.feedback.text():
            self.feedback.setText("Station centre is on a known free cell.")

    def revert(self):
        if self.snapshot is None:
            return
        selected = self.selected
        self.draft = deepcopy(self.saved)
        self.station_choices(selected if selected in self.draft else None)
        self.feedback.setText("Showing the saved station layout.")

    def closeEvent(self, event):
        if self.saved != self.draft and Q.QMessageBox.question(
                self, "Discard Draft?", "Close without saving station changes?") != Q.QMessageBox.StandardButton.Yes:
            event.ignore()
            return
        super().closeEvent(event)

    def save(self):
        if not self.save_button.isEnabled():
            return
        try:
            with NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.station_file.parent,
                                    prefix=".stations-", delete=False) as stream:
                temp = Path(stream.name)
                json.dump(dict(mode="offline_draft", frame=self.snapshot["frame"], stations=self.draft),
                          stream, indent=2)
                stream.write("\n")
            try:
                temp.replace(self.station_file)
            finally:
                temp.unlink(missing_ok=True)
        except OSError as exc:
            self.feedback.setText(f"Could not save: {exc}")
            return
        self.saved = deepcopy(self.draft)
        self.sync()
        self.feedback.setText(f"Saved locally: {self.station_file.name}")




    def button(self, layout, name, action):
        button = Q.QPushButton(name)
        layout.addWidget(button)
        button.clicked.connect(action)
        return button

    def section(self, title):
        box = Q.QGroupBox(title)
        self.pages.addWidget(box)
        return Q.QVBoxLayout(box)

    def make_editor(self):
        layout = self.section("Edit Stations")
        self.station_list = Q.QComboBox()
        self.station_list.currentTextChanged.connect(self.select_station)
        layout.addWidget(self.station_list)
        actions = Q.QHBoxLayout()
        layout.addLayout(actions)
        self.button(actions, "Add Pickup", lambda: self.add_station("Pickup"))
        self.button(actions, "Add Drop-off", lambda: self.add_station("Drop-off"))
        self.delete_button = self.button(actions, "Delete", self.delete_station)
        self.properties = Q.QWidget()
        layout.addWidget(self.properties)
        form = Q.QFormLayout(self.properties)
        form.setContentsMargins(0, 0, 0, 0)
        self.station_name = Q.QLineEdit()
        self.station_name.editingFinished.connect(self.rename_station)
        form.addRow("Station Name", self.station_name)
        self.kind = Q.QComboBox()
        self.kind.addItems(["Pickup", "Drop-off"])
        self.kind.currentTextChanged.connect(self.edit_fields)
        form.addRow("Type", self.kind)
        self.fields = []
        for label, lo, hi in (("X (m)", -10000, 10000), ("Y (m)", -10000, 10000),
                              ("Heading (deg)", -180, 180), ("Width (m)", .1, 100), ("Height (m)", .1, 100)):
            field = Q.QDoubleSpinBox()
            field.setRange(lo, hi)
            field.setDecimals(3)
            field.setSingleStep(5 if label.startswith("Heading") else .1)
            field.valueChanged.connect(self.edit_fields)
            self.fields.append(field)
            form.addRow(label, field)
        snaps = Q.QHBoxLayout()
        layout.addLayout(snaps)
        self.grid_snap = Q.QCheckBox("Grid Snap (0.5 m)")
        self.angle_snap = Q.QCheckBox("Angle Snap (15 deg)")
        for control in (self.grid_snap, self.angle_snap):
            snaps.addWidget(control)
            control.toggled.connect(self.update_snap)
        tip = Q.QLabel("The centre must be on a known free cell. Dimensions are visual.")
        tip.setWordWrap(True)
        layout.addWidget(tip)

    def extent(self):
        s = self.snapshot
        x, y = s["origin_m"]
        return x, y, s["width"] * s["resolution_m"], s["height"] * s["resolution_m"]

    def fit_map(self):
        if self.snapshot is None:
            return
        x, y, w, h = self.extent()
        points = [(x, y), (x+w, y+h)] + [s["position_m"] for s in self.saved.values()]
        xs, ys = zip(*points)
        self.view.setRange(xRange=(min(xs), max(xs)), yRange=(min(ys), max(ys)), padding=.035)

    def station_choices(self, name):
        with C.QSignalBlocker(self.station_list):
            self.station_list.clear()
            self.station_list.addItems(list(self.draft))
            self.station_list.setCurrentIndex(self.station_list.findText(name or ""))
        self.select_station(name or "")

    def select_station(self, name):
        if self.draft is None:
            return
        self.placing = None
        self.selected = name if name in self.draft else None
        self.redraw_stations()
        self.rebuild_roi()
        self.sync_fields()
        self.sync()

    def add_station(self, kind):
        self.placing = kind
        self.layers["Stations"].setChecked(True)
        self.feedback.setText(f"Click a known free cell to place a {kind.lower()} station.")
        self.sync()

    def delete_station(self):
        if self.selected is not None:
            del self.draft[self.selected]
            self.station_choices(next(iter(self.draft), None))
            self.feedback.setText("Station removed from the draft.")

    def redraw_stations(self):
        for item in self.markers:
            self.plot.removeItem(item)
        self.markers.clear()
        for name, entry in (self.saved if self.draft is None else self.draft).items():
            x, y = entry["position_m"]
            yaw = entry["yaw_rad"]
            color = "#137b66" if entry["type"] == "Pickup" else "#ba3e50"
            dot = pg.ScatterPlotItem([x], [y], size=10, symbol="+", brush=color, pen=pg.mkPen(color, width=2))
            label = pg.TextItem(name, color=color, anchor=(0, 1), fill=pg.mkBrush(255, 255, 255, 216))
            label.setPos(x, y)
            arrow = pg.ArrowItem(pos=(x+.75*math.cos(yaw), y+.75*math.sin(yaw)),
                                 angle=180-math.degrees(yaw), headLen=11, tailLen=9, brush=color, pen=None)
            for item in (dot, label, arrow):
                item.setZValue(8)
                self.plot.addItem(item, ignoreBounds=True)
                item.setVisible(self.layers["Stations"].isChecked())
                self.markers.append(item)

    def rebuild_roi(self):
        if self.roi is not None:
            self.plot.removeItem(self.roi)
            self.roi = None
        if self.selected is None:
            return
        entry = self.draft[self.selected]
        self.roi = pg.ROI((0, 0), (entry["width_m"], entry["height_m"]),
                          pen=pg.mkPen("#0079bb", width=2), hoverPen=pg.mkPen("#025479", width=2.5),
                          translateSnap=self.grid_snap.isChecked(), scaleSnap=self.grid_snap.isChecked(),
                          rotateSnap=self.angle_snap.isChecked(), snapSize=.5, invertible=False)
        for x, y in [(0, 0), (1, 0), (0, 1), (1, 1), (0, .5), (1, .5), (.5, 0), (.5, 1)]:
            self.roi.addScaleHandle((x, y), (1-x, 1-y))
        self.roi.addRotateHandle((.5, 1.28), (.5, .5))
        self.roi.setZValue(10)
        self.plot.addItem(self.roi, ignoreBounds=True)
        self.roi.setVisible(self.layers["Stations"].isChecked())
        self.set_roi_pose(entry)
        self.roi.sigRegionChanged.connect(self.roi_changed)
        self.roi.sigRegionChangeFinished.connect(self.roi_finished)

    def set_roi_pose(self, entry):
        x, y = entry["position_m"]
        yaw = entry["yaw_rad"]
        w, h = entry["width_m"], entry["height_m"]
        dx = (w*math.cos(yaw) - h*math.sin(yaw)) / 2
        dy = (w*math.sin(yaw) + h*math.cos(yaw)) / 2
        with C.QSignalBlocker(self.roi):
            # Update the handles and the outline together before emitting a change.
            self.roi.setState({"pos": (x-dx, y-dy), "size": (w,h), "angle": math.degrees(yaw)})

    def roi_changed(self):
        w, h = self.roi.size()
        centre = self.roi.mapToParent(C.QPointF(w/2, h/2))
        entry = self.draft[self.selected]
        entry.update(position_m=[centre.x(), centre.y()], width_m=max(.1, w), height_m=max(.1, h),
                     yaw_rad=math.remainder(math.radians(self.roi.angle()), math.tau))
        self.sync_fields()
        self.redraw_stations()
        self.sync()

    def roi_finished(self):
        entry = self.draft[self.selected]
        if self.grid_snap.isChecked():
            entry["position_m"] = [round(v*2)/2 for v in entry["position_m"]]
        if self.angle_snap.isChecked():
            step = math.pi/12
            entry["yaw_rad"] = round(entry["yaw_rad"]/step)*step
        self.set_roi_pose(entry)
        self.sync_fields()
        self.redraw_stations()
        self.sync()

    def update_snap(self):
        if self.roi is not None:
            self.roi.translateSnap = self.roi.scaleSnap = self.grid_snap.isChecked()
            self.roi.rotateSnap = self.angle_snap.isChecked()

    def sync_fields(self):
        active = self.selected is not None
        self.properties.setEnabled(active)
        self.delete_button.setEnabled(active)
        if not active:
            self.station_name.clear()
            return
        entry = self.draft[self.selected]
        self.station_name.setText(self.selected)
        with C.QSignalBlocker(self.kind):
            self.kind.setCurrentText(entry["type"])
        values = [*entry["position_m"], math.degrees(entry["yaw_rad"]), entry["width_m"], entry["height_m"]]
        for field, value in zip(self.fields, values):
            with C.QSignalBlocker(field):
                field.setValue(value)

    def edit_fields(self):
        if self.selected is None:
            return
        x, y, angle, width, height = [field.value() for field in self.fields]
        entry = self.draft[self.selected]
        entry.update(type=self.kind.currentText(), position_m=[x, y], yaw_rad=math.radians(angle),
                     width_m=width, height_m=height)
        self.set_roi_pose(entry)
        self.redraw_stations()
        self.sync()

    def rename_station(self):
        if self.selected is None:
            return
        name = self.station_name.text().strip()
        if name == self.selected:
            return
        if not name or name in self.draft:
            self.feedback.setText("Choose a unique station name.")
            self.station_name.setText(self.selected)
            return
        self.draft[name] = self.draft.pop(self.selected)
        self.station_choices(name)

    def nearby_station(self, scene, kind=None):
        if not self.layers["Stations"].isChecked():
            return None
        positions = self.saved if self.draft is None else self.draft
        ranked = []
        for name, entry in positions.items():
            if kind is None or entry["type"] == kind:
                anchor = self.view.mapViewToScene(C.QPointF(*entry["position_m"]))
                ranked.append((math.hypot(anchor.x()-scene.x(), anchor.y()-scene.y()), name))
        distance, name = min(ranked, default=(math.inf, None))
        return name if distance <= 22 else None

    def station_error(self):
        for name, entry in self.draft.items():
            if entry != self.saved.get(name) and not free(self.snapshot, entry["position_m"]):
                return f"{name} must be placed on a known free cell."
        return ""



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("survey", type=Path, nargs="?", help="survey.json or its mission directory")
    parser.add_argument("--facility", type=Path, help="Facility log directory containing run.json")
    parser.add_argument("--live", action="store_true", help="Watch the running survey and copy operator commands.")
    args = parser.parse_args()
    app = Q.QApplication(sys.argv[:1])
    window = MapViewerEditor(args.survey, args.facility, args.live)
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
