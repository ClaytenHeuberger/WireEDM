from collections import defaultdict
import math
import sys
import os
import ezdxf
from ezdxf import path, edgeminer, edgesmith
import networkx as nx
from pathlib import Path
import numpy as np

from PyQt6.QtCore import Qt, QStorageInfo, QThread, pyqtSignal, QPointF, QRectF
from PyQt6.QtGui import QPainter, QPixmap, QPen, QColor, QFont, QPolygonF

from PyQt6.QtWidgets import (
    QApplication,
    QComboBox,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QHBoxLayout,
    QWidget,
    QListWidget,
    QListWidgetItem,
    QSizePolicy,
    QTabWidget,
    QGroupBox,
    QFormLayout,
    QGridLayout,
    QMessageBox,
    QProgressDialog
)

INPUT_FILE = os.path.expanduser("~/DXF_Files/Circle.dxf")

MAX_STEP_M = 0.005        # Max distance between consecutive points (5 microns)
CURVE_TOLERANCE = 0.001   # Max curve deviation (1 micron)
WORKSPACE_BOUNDS = 300    # Workspace dimensions in mm (~12 inches)

all_points = []

import math

def subdivide_paths(ordered_paths, max_distance=MAX_STEP_M):
    if max_distance <= 0:
        raise ValueError("max_distance must be greater than zero")

    subdivided_paths = []

    for path_points in ordered_paths:
        if len(path_points) < 2:
            subdivided_paths.append([
                (pt[0], pt[1]) for pt in path_points
            ])
            continue

        # Keep only X and Y coordinates
        path_points = [(pt[0], pt[1]) for pt in path_points]

        new_points = [path_points[0]]

        for i in range(len(path_points) - 1):
            x1, y1 = path_points[i]
            x2, y2 = path_points[i + 1]

            distance = math.hypot(x2 - x1, y2 - y1)

            num_segments = max(1, math.ceil(distance / max_distance))

            for j in range(1, num_segments + 1):
                t = j / num_segments

                x = x1 + t * (x2 - x1)
                y = y1 + t * (y2 - y1)

                new_points.append((x, y))

        subdivided_paths.append(new_points)

    return subdivided_paths

def dxf_to_ordered_paths(
    filename,
    connection_tolerance=MAX_STEP_M,
    curve_tolerance=CURVE_TOLERANCE
):
    doc = ezdxf.readfile(filename)
    msp = doc.modelspace()

    entities = []

    # Extract individual entity paths
    for entity in msp:
        try:
            p = path.make_path(entity)

            pts = list(
                p.flattening(distance=curve_tolerance)
            )

            if len(pts) >= 2:
                entities.append(pts)

        except Exception as e:
            print(f"Skipping {entity.dxftype()}: {e}")

    # Endpoint matching
    endpoints = []

    for i, pts in enumerate(entities):
        endpoints.append((i, 0, pts[0]))
        endpoints.append((i, 1, pts[-1]))

    # Cluster endpoints that are within tolerance
    parent = list(range(len(endpoints)))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a, b):
        a = find(a)
        b = find(b)

        if a != b:
            parent[b] = a

    for i in range(len(endpoints)):
        for j in range(i + 1, len(endpoints)):
            a = endpoints[i][2]
            b = endpoints[j][2]

            distance = np.hypot(
                a.x - b.x,
                a.y - b.y
            )

            if distance <= connection_tolerance:
                union(i, j)

    # Build endpoint connectivity graph
    graph = defaultdict(list)

    for i, (entity_idx, side, _) in enumerate(endpoints):
        graph[find(i)].append((entity_idx, side))

    # Map each entity to its start/end nodes
    entity_nodes = {}

    for i in range(len(entities)):
        start = find(2 * i)
        end = find(2 * i + 1)

        entity_nodes[i] = (start, end)

    # Find connected components
    ordered_paths = []
    unused = set(range(len(entities)))

    while unused:
        component = set()
        stack = [next(iter(unused))]

        while stack:
            idx = stack.pop()

            if idx in component:
                continue

            component.add(idx)

            for node in entity_nodes[idx]:
                for neighbor, _ in graph[node]:
                    if neighbor not in component:
                        stack.append(neighbor)

        # Check for ambiguous branches
        component_nodes = set()

        for idx in component:
            component_nodes.update(entity_nodes[idx])

        for node in component_nodes:
            degree = sum(
                1 for idx in component
                if node in entity_nodes[idx]
            )

            if degree > 2:
                raise ValueError(
                    f"Ambiguous cutting branch at node {node}. "
                    "Manual ordering is required."
                )

        # Find starting endpoint (degree 1).
        # If closed loop, use first entity's starting endpoint.
        start_nodes = [
            node for node in component_nodes
            if sum(node in entity_nodes[i] for i in component) == 1
        ]

        if start_nodes:
            current = start_nodes[0]
        else:
            first_entity = min(component)
            current = entity_nodes[first_entity][0]

        ordered = []
        remaining = component.copy()

        while remaining:
            candidates = [
                idx for idx in remaining
                if current in entity_nodes[idx]
            ]

            if not candidates:
                break

            idx = min(candidates)

            start, end = entity_nodes[idx]
            pts = entities[idx]

            if current == start:
                ordered.extend(pts if not ordered else pts[1:])
                current = end
            else:
                reversed_pts = pts[::-1]
                ordered.extend(
                    reversed_pts if not ordered
                    else reversed_pts[1:]
                )
                current = start

            remaining.remove(idx)

        ordered_paths.append(ordered)
        unused -= component

    return ordered_paths

def generate_points(dxf_path=INPUT_FILE, curve_tolerance=CURVE_TOLERANCE):
    ordered_paths = dxf_to_ordered_paths(
        dxf_path,
        curve_tolerance=curve_tolerance
    )

    subdivided_paths = subdivide_paths(
        ordered_paths,
        max_distance=MAX_STEP_M
    )

    # Combine paths and validate all consecutive points.
    new_points = []

    for points in subdivided_paths:
        for coord in points:
            if not new_points or new_points[-1] != coord:
                new_points.append(coord)

    # Check distance between every consecutive point.
    for i in range(1, len(new_points)):
        x1, y1 = new_points[i - 1]
        x2, y2 = new_points[i]

        distance = math.hypot(x2 - x1, y2 - y1)

        if distance > MAX_STEP_M + 1e-9:
            raise ValueError(
                f"Gap detected between points {i - 1} and {i}.\n"
                f"Distance: {distance:.6f}\n"
                f"Maximum allowed: {MAX_STEP_M:.6f}"
            )

    if len(new_points) < 2:
        raise ValueError("The DXF file does not contain enough points.")

    all_points.clear()
    all_points.extend(new_points)

    return all_points

class DxfScannerThread(QThread):
    file_found = pyqtSignal(str, str, float)
    scan_finished = pyqtSignal(int)

    def __init__(self, drive_path):
        super().__init__()
        self.drive_path = drive_path
        self._running = True

    def run(self):
        count = 0
        
        try:
            for root, dirs, files in os.walk(self.drive_path):
                if not self._running:
                    break

                for filename in files:
                    if not self._running:
                        break

                    if filename.lower().endswith(".dxf"):
                        file_path = os.path.join(root, filename)
                        size_kb = os.path.getsize(file_path) / 1024.0
                        self.file_found.emit(filename, file_path, size_kb)
                        
                        count += 1

        except Exception as e:
            print(f"Error scanning drive: {e}")

        finally:
            self.scan_finished.emit(count)

    def stop(self):
        self._running = False

class DXFLoaderThread(QThread):
    finished_loading = pyqtSignal(object)
    failed_loading = pyqtSignal(str)

    def __init__(self, file_path):
        super().__init__()
        self.file_path = file_path

    def run(self):
        try:
            generate_points(self.file_path)

            # Return a copy of the generated points.
            self.finished_loading.emit(list(all_points))

        except Exception as e:
            self.failed_loading.emit(str(e))
                   
class MainWindow(QMainWindow):
    
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Wire EDM Controller")
        self.resize(1100, 750)
        self.setMinimumSize(800, 600)

        # Main tab container
        self.stack = QTabWidget()
        self.stack.setDocumentMode(True)
        self.stack.setTabPosition(QTabWidget.TabPosition.North)
        self.setCentralWidget(self.stack)

        # Create screens
        self.home_screen = self.create_home_screen()
        self.settings_screen = self.create_settings_screen()
        self.import_screen = self.create_import_screen()
        self.status_screen = self.create_status_screen()
        self.detail_screen = self.create_detail_screen()

        # Add tabs
        self.stack.addTab(self.home_screen, "Home")
        self.stack.addTab(self.import_screen, "Import File")
        self.stack.addTab(self.status_screen, "Status")
        self.stack.addTab(self.settings_screen, "Settings")

        # Styling
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #f0f0f0;
                color: #222222;
            }

            QLabel {
                color: #222222;
                font-size: 13px;
            }

            QTabWidget::pane {
                border: 1px solid #bbbbbb;
                background-color: #f0f0f0;
            }

            QTabBar::tab {
                background-color: #d6d6d6;
                color: #222222;
                padding: 12px 28px;
                margin-right: 2px;
                font-size: 14px;
            }

            QTabBar::tab:selected {
                background-color: #f0f0f0;
                color: #111111;
                font-weight: bold;
                border-bottom: 3px solid #2878c8;
            }

            QGroupBox {
                color: #222222;
                font-weight: bold;
                border: 1px solid #aaaaaa;
                border-radius: 6px;
                margin-top: 12px;
                padding: 12px;
            }

            QGroupBox::title {
                color: #222222;
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }

            QPushButton {
                background-color: #dddddd;
                color: #222222;
                border: 1px solid #aaaaaa;
                border-radius: 4px;
                padding: 8px 14px;
                min-height: 28px;
            }

            QPushButton:hover {
                background-color: #cccccc;
            }

            QComboBox, QListWidget, QLineEdit {
                background-color: #ffffff;
                color: #222222;
                border: 1px solid #aaaaaa;
                padding: 5px;
            }

            QComboBox QAbstractItemView {
                background-color: #ffffff;
                color: #222222;
                selection-background-color: #2878c8;
                selection-color: white;
            }
        """)


    def create_home_screen(self) -> QWidget:
        screen = QWidget()
        main_layout = QVBoxLayout(screen)
        main_layout.setContentsMargins(20, 20, 20, 20)
        main_layout.setSpacing(15)

        # Header
        header = QLabel("Wire EDM Controller")
        header.setStyleSheet("font-size: 24px; font-weight: bold;")
        main_layout.addWidget(header)

        subtitle = QLabel("Machine overview and cutting workspace")
        subtitle.setStyleSheet("color: #666666;")
        main_layout.addWidget(subtitle)

        # Main content area
        content_layout = QHBoxLayout()
        content_layout.setSpacing(20)

        # Left: File information and controls
        left_panel = QVBoxLayout()

        file_group = QGroupBox("Current File")
        file_layout = QVBoxLayout(file_group)

        self.home_file_label = QLabel("No file selected")
        self.home_file_label.setWordWrap(True)
        file_layout.addWidget(self.home_file_label)

        import_btn = QPushButton("Import DXF File")
        import_btn.clicked.connect(
            lambda: self.stack.setCurrentWidget(self.import_screen)
        )
        file_layout.addWidget(import_btn)

        left_panel.addWidget(file_group)

        machine_group = QGroupBox("Machine Controls")
        machine_layout = QVBoxLayout(machine_group)

        self.start_button = QPushButton("Start Cutting")
        self.start_button.setMinimumHeight(65)
        self.start_button.setStyleSheet("""
            QPushButton {
                background-color: #2878c8;
                color: white;
                font-size: 16px;
                font-weight: bold;
                border-radius: 5px;
            }
            QPushButton:hover {
                background-color: #1d65aa;
            }
        """)
        self.start_button.hide()

        machine_layout.addWidget(self.start_button)

        stop_button = QPushButton("Emergency Stop")
        stop_button.setMinimumHeight(50)
        stop_button.setStyleSheet("""
            QPushButton {
                background-color: #c83232;
                color: white;
                font-weight: bold;
                border-radius: 5px;
            }
        """)
        machine_layout.addWidget(stop_button)

        left_panel.addWidget(machine_group)
        left_panel.addStretch()

        content_layout.addLayout(left_panel, 1)

        # Center: Coordinate workspace
        workspace_group = QGroupBox("Cutting Path Preview")
        workspace_layout = QVBoxLayout(workspace_group)

        self.canvas = CoordinateCanvas()
        self.canvas.setMinimumSize(400, 400)
        self.canvas.setSizePolicy(
            QSizePolicy.Policy.Expanding,
            QSizePolicy.Policy.Expanding
        )

        workspace_layout.addWidget(self.canvas)

        content_layout.addWidget(workspace_group, 3)

        main_layout.addLayout(content_layout, 1)

        # Footer
        footer = QLabel("Wire EDM | Ready")
        footer.setStyleSheet("color: #777777;")
        main_layout.addWidget(footer)

        return screen


    def create_settings_screen(self) -> QWidget:
        screen = QWidget()
        layout = QVBoxLayout(screen)
        layout.setContentsMargins(25, 25, 25, 25)
        layout.setSpacing(15)

        header = QLabel("Machine Settings")
        header.setStyleSheet("font-size: 24px; font-weight: bold;")
        layout.addWidget(header)

        # Motion settings
        motion_group = QGroupBox("Motion Settings")
        motion_layout = QFormLayout(motion_group)

        motion_layout.addRow("Maximum Step Distance:", QLabel("0.005 mm"))
        motion_layout.addRow("Curve Tolerance:", QLabel("0.001 mm"))
        motion_layout.addRow("X-Axis Speed:", QLabel("--"))
        motion_layout.addRow("Y-Axis Speed:", QLabel("--"))

        layout.addWidget(motion_group)

        # Hardware settings
        hardware_group = QGroupBox("Hardware Configuration")
        hardware_layout = QFormLayout(hardware_group)

        hardware_layout.addRow("Main Controller:", QLabel("Raspberry Pi 4"))
        hardware_layout.addRow("Motion Controller:", QLabel("Teensy 4.1"))
        hardware_layout.addRow("Communication:", QLabel("USB Serial"))

        layout.addWidget(hardware_group)

        layout.addStretch()
        return screen


    def create_import_screen(self) -> QWidget:
        screen = QWidget()
        layout = QVBoxLayout(screen)
        layout.setContentsMargins(25, 25, 25, 25)
        layout.setSpacing(15)

        header = QLabel("Import DXF File")
        header.setStyleSheet("font-size: 24px; font-weight: bold;")
        layout.addWidget(header)

        description = QLabel(
            "Select a USB drive and scan for available DXF cutting files."
        )
        description.setStyleSheet("color: #666666;")
        layout.addWidget(description)

        # USB drive selection
        drive_group = QGroupBox("USB Drive")
        drive_layout = QHBoxLayout(drive_group)

        self.drive_combo = QComboBox()

        refresh_btn = QPushButton("Refresh Drives")
        refresh_btn.clicked.connect(self.refresh_drives)

        self.scan_btn = QPushButton("Scan USB")
        self.scan_btn.clicked.connect(self.start_scan)

        drive_layout.addWidget(QLabel("Drive:"))
        drive_layout.addWidget(self.drive_combo, 1)
        drive_layout.addWidget(refresh_btn)
        drive_layout.addWidget(self.scan_btn)

        layout.addWidget(drive_group)

        # File list
        files_group = QGroupBox("Available DXF Files")
        files_layout = QVBoxLayout(files_group)

        self.file_list = QListWidget()
        self.file_list.itemSelectionChanged.connect(
            self.on_selection_changed
        )
        self.file_list.itemDoubleClicked.connect(
            self.go_to_detail_screen
        )

        files_layout.addWidget(self.file_list)
        layout.addWidget(files_group, 1)

        # Bottom status and action
        bottom_layout = QHBoxLayout()

        self.status_label = QLabel(
            "Select a drive and click Scan USB."
        )
        self.status_label.setStyleSheet("color: #555555;")

        self.open_btn = QPushButton("Open Selected File")
        self.open_btn.setEnabled(False)
        self.open_btn.clicked.connect(self.go_to_detail_screen)

        bottom_layout.addWidget(self.status_label, 1)
        bottom_layout.addWidget(self.open_btn)

        layout.addLayout(bottom_layout)

        # Populate available drives
        self.refresh_drives()

        return screen


    def create_status_screen(self) -> QWidget:
        screen = QWidget()
        layout = QVBoxLayout(screen)
        layout.setContentsMargins(25, 25, 25, 25)
        layout.setSpacing(20)

        header = QLabel("Machine Status")
        header.setStyleSheet("font-size: 24px; font-weight: bold;")
        layout.addWidget(header)

        subtitle = QLabel("Live machine information and diagnostics")
        subtitle.setStyleSheet("color: #666666;")
        layout.addWidget(subtitle)

        # Overall machine state
        state_group = QGroupBox("Machine Overview")
        state_layout = QFormLayout(state_group)

        state_layout.addRow("Machine State:", QLabel("Idle"))
        state_layout.addRow("Controller Connection:", QLabel("Disconnected"))
        state_layout.addRow("Emergency Stop:", QLabel("Not Engaged"))
        state_layout.addRow("Active Cutting File:", QLabel("None"))

        layout.addWidget(state_group)

        # Position information
        position_group = QGroupBox("Axis Position")
        position_layout = QGridLayout(position_group)

        position_layout.addWidget(QLabel("Axis"), 0, 0)
        position_layout.addWidget(QLabel("Current Position"), 0, 1)
        position_layout.addWidget(QLabel("Target Position"), 0, 2)

        position_layout.addWidget(QLabel("X"), 1, 0)
        position_layout.addWidget(QLabel("0.000 mm"), 1, 1)
        position_layout.addWidget(QLabel("0.000 mm"), 1, 2)

        position_layout.addWidget(QLabel("Y"), 2, 0)
        position_layout.addWidget(QLabel("0.000 mm"), 2, 1)
        position_layout.addWidget(QLabel("0.000 mm"), 2, 2)

        layout.addWidget(position_group)

        # Cutting progress
        progress_group = QGroupBox("Cutting Progress")
        progress_layout = QFormLayout(progress_group)

        progress_layout.addRow("Points Generated:", QLabel("0"))
        progress_layout.addRow("Current Point:", QLabel("0"))
        progress_layout.addRow("Total Points:", QLabel("0"))
        progress_layout.addRow("Progress:", QLabel("0%"))
        progress_layout.addRow("Elapsed Time:", QLabel("00:00:00"))

        layout.addWidget(progress_group)

        # Diagnostics
        diagnostics_group = QGroupBox("Diagnostics")
        diagnostics_layout = QFormLayout(diagnostics_group)

        diagnostics_layout.addRow("Last Error:", QLabel("None"))
        diagnostics_layout.addRow("Remaining Wire:", QLabel("-- m"))
        diagnostics_layout.addRow("Dielectric Conductivity:", QLabel("-- S/m"))
        diagnostics_layout.addRow("Wire Tension:", QLabel("-- N"))
        diagnostics_layout.addRow("Spark Generator Voltage:", QLabel("-- V"))

        layout.addWidget(diagnostics_group)

        layout.addStretch()
        return screen

    def create_detail_screen(self) -> QWidget:
        screen = QWidget()
        layout = QVBoxLayout(screen)

        self.detail_title = QLabel("<h2>File Details</h2>")
        self.detail_path = QLabel("")
        self.detail_path.setWordWrap(True)

        back_btn = QPushButton("Back to Home")
        back_btn.clicked.connect(
            lambda: self.stack.setCurrentWidget(self.home_screen)
        )

        layout.addWidget(self.detail_title)
        layout.addWidget(self.detail_path)
        layout.addStretch()
        layout.addWidget(back_btn)

        return screen


    def refresh_drives(self):
        self.drive_combo.clear()
        for volume in QStorageInfo.mountedVolumes():
            if volume.isValid() and volume.isReady():
                root = volume.rootPath()
                name = volume.displayName() or root

                if sys.platform == "win32" and root.upper().startswith("C:"):
                    continue
                if sys.platform == "darwin" and not root.startswith("/Volumes/"):
                    continue
                if sys.platform.startswith("linux") and not root.startswith(("/media", "/mnt", "/run/media")):
                    continue

                self.drive_combo.addItem(f"{name} ({root})", root)

        has_drives = self.drive_combo.count() > 0
        if not has_drives:
            self.drive_combo.addItem("No USB drives detected", None)
        self.scan_btn.setEnabled(has_drives)

    def start_scan(self):
        drive_path = self.drive_combo.currentData()
        if not drive_path:
            return

        self.file_list.clear()
        self.open_btn.setEnabled(False)
        self.scan_btn.setEnabled(False)
        self.status_label.setText(f"Searching {drive_path}...")

        self.scanner_thread = DxfScannerThread(drive_path)
        self.scanner_thread.file_found.connect(self.add_file_to_list)
        self.scanner_thread.scan_finished.connect(self.on_scan_finished)
        self.scanner_thread.start()

    def add_file_to_list(self, filename: str, full_path: str, size_kb: float):
        """Adds a clean row to QListWidget while storing the full path in UserRole."""
        item = QListWidgetItem(f"{filename}   ({size_kb:.1f} KB)")
        item.setData(Qt.ItemDataRole.UserRole, full_path)
        item.setToolTip(full_path)
        self.file_list.addItem(item)

    def on_scan_finished(self, count: int):
        self.scan_btn.setEnabled(True)
        self.status_label.setText(f"Found {count} .dxf file(s).")

    def on_selection_changed(self):
        self.open_btn.setEnabled(len(self.file_list.selectedItems()) > 0)

    def go_to_detail_screen(self):
        selected_item = self.file_list.currentItem()

        if selected_item is None:
            return

        full_path = selected_item.data(Qt.ItemDataRole.UserRole)

        self.start_button.setVisible(True)
        self.start_button.setEnabled(False)

        # Create loading dialog
        self.loading_dialog = QProgressDialog(
            "Loading and validating DXF file...",
            None,
            0,
            0,
            self
        )

        self.loading_dialog.setWindowTitle("Please Wait")
        self.loading_dialog.setWindowModality(
            Qt.WindowModality.ApplicationModal
        )
        self.loading_dialog.setCancelButton(None)
        self.loading_dialog.setMinimumDuration(0)
        self.loading_dialog.setMinimumWidth(350)
        self.loading_dialog.show()

        # Start background DXF processing
        self.dxf_thread = DXFLoaderThread(full_path)

        self.dxf_thread.finished_loading.connect(
            self.on_dxf_loaded
        )

        self.dxf_thread.failed_loading.connect(
            self.on_dxf_error
        )

        self.dxf_thread.start()


    def on_dxf_loaded(self, points):
        self.home_file_label.setText(
            os.path.basename(self.dxf_thread.file_path)
        )

        self.canvas.set_points(points)

        self.start_button.setVisible(True)
        self.start_button.setEnabled(True)

        self.stack.setCurrentWidget(self.home_screen)

        # Close only after canvas data has been updated.
        self.loading_dialog.close()


    def on_dxf_error(self, error):
        self.home_file_label.setText("No valid file loaded")
        self.canvas.set_points([])

        self.start_button.setVisible(True)
        self.start_button.setEnabled(False)

        self.loading_dialog.close()

        QMessageBox.critical(
            self,
            "Invalid DXF File",
            f"The selected file cannot be used for cutting.\n\n{error}"
        )



class CoordinateCanvas(QWidget):
    """Custom widget that draws a coordinate grid, workspace boundary, and point array."""

    def __init__(self, image_path: str | None = None, parent=None,
                 max_bounds_mm=(WORKSPACE_BOUNDS, WORKSPACE_BOUNDS)):
        super().__init__(parent)
        self.setMinimumSize(500, 400)

        self.pixmap = QPixmap(image_path) if image_path else QPixmap()
        self.points = []
        self.display_paths = []

        # Maximum physical workspace dimensions (width, height) in mm
        self.max_bounds_mm = max_bounds_mm

        # Pixels per millimeter
        self.scale_factor = 1.0
        self._auto_fit_scale()

    def set_max_bounds(self, width_mm: float, height_mm: float):
        """Updates the maximum workspace dimensions in mm."""
        if width_mm <= 0 or height_mm <= 0:
            raise ValueError("Workspace dimensions must be positive.")

        self.max_bounds_mm = (width_mm, height_mm)
        self._auto_fit_scale()
        self.update()


    def set_points(self, points):
        """Stores all points and prepares optimized display geometry."""
        self.points = points
        self._auto_fit_scale()
        self.update()

        self.display_paths = []

        if not points:
            self.update()
            return

        max_display_points = 20000
        stride = max(1, math.ceil(len(points) / max_display_points))

        num_groups = 32
        groups = [QPolygonF() for _ in range(num_groups)]

        total = len(points)

        for i in range(0, total, stride):
            x, y = points[i]

            group_index = min(
                num_groups - 1,
                int((i / max(1, total - 1)) * num_groups)
            )

            groups[group_index].append(QPointF(x, y))

        start_color = QColor(255, 0, 0)
        end_color = QColor(255, 255, 0)

        for i, group in enumerate(groups):
            if not group:
                continue

            t = i / (num_groups - 1)
            color = self.lerp_color(start_color, end_color, t)

            self.display_paths.append((group, color))

        self.update()

    def _auto_fit_scale(self):
        """Automatically zooms to fit all DXF points inside the canvas."""

        margin = 40

        available_width = max(1, self.width() - margin)
        available_height = max(1, self.height() - margin)

        # If no points are loaded, fit the workspace.
        if not self.points:
            self.scale_factor = min(
                available_width / self.max_bounds_mm[0],
                available_height / self.max_bounds_mm[1]
            )
            return

        # Find DXF coordinate extents.
        min_x = min(p[0] for p in self.points)
        max_x = max(p[0] for p in self.points)
        min_y = min(p[1] for p in self.points)
        max_y = max(p[1] for p in self.points)

        # Include padding around the file.
        padding = 10  # mm

        dxf_width = max(max_x - min_x + 2 * padding, 1)
        dxf_height = max(max_y - min_y + 2 * padding, 1)

        # Calculate scale to fit the entire DXF.
        self.scale_factor = min(
            available_width / dxf_width,
            available_height / dxf_height
        )

    def resizeEvent(self, event):
        self._auto_fit_scale()
        super().resizeEvent(event)

    def set_image(self, image_path: str):
        """Loads a new background image and triggers a repaint."""
        self.pixmap = QPixmap(image_path)
        self.update()

    def get_nice_grid_step(self, scale_factor: float, target_px: float = 60.0) -> float:
        """Picks a clean millimeter interval (1, 2, 5, 10...) close to target_px."""
        if scale_factor <= 0:
            return 1.0

        raw_mm = target_px / scale_factor
        exponent = math.floor(math.log10(raw_mm))
        fraction = raw_mm / (10 ** exponent)

        if fraction < 1.5:
            nice = 1.0
        elif fraction < 3.5:
            nice = 2.0
        elif fraction < 7.5:
            nice = 5.0
        else:
            nice = 10.0

        return nice * (10 ** exponent)

    def lerp_color(self, start, end, t):
        return QColor(
            int(start.red() + (end.red() - start.red()) * t),
            int(start.green() + (end.green() - start.green()) * t),
            int(start.blue() + (end.blue() - start.blue()) * t)
        )

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        painter.fillRect(self.rect(), QColor("#bfbfbf"))

        cx = self.width() / 2.0
        cy = self.height() / 2.0

        if self.points:
            min_x = min(p[0] for p in self.points)
            max_x = max(p[0] for p in self.points)
            min_y = min(p[1] for p in self.points)
            max_y = max(p[1] for p in self.points)

            origin_x = (min_x + max_x) / 2
            origin_y = (min_y + max_y) / 2
        else:
            origin_x = 0
            origin_y = 0

        # Draw background image
        if not self.pixmap.isNull():
            scaled = self.pixmap.scaled(
                self.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            img_x = (self.width() - scaled.width()) / 2.0
            img_y = (self.height() - scaled.height()) / 2.0
            painter.drawPixmap(QPointF(img_x, img_y), scaled)

        # Coordinate system: origin centered, +Y points upward
        painter.save()
        painter.translate(
            cx - origin_x * self.scale_factor,
            cy + origin_y * self.scale_factor
        )
        painter.scale(1.0, -1.0)

        max_x = int(cx)
        max_y = int(cy)

        # Draw subtle background grid
        grid_step = max(1, int(50 * self.scale_factor))
        grid_pen = QPen(QColor(255, 255, 255, 30), 1)
        painter.setPen(grid_pen)

        for x in range(0, max_x, grid_step):
            painter.drawLine(x, -max_y, x, max_y)
            painter.drawLine(-x, -max_y, -x, max_y)

        for y in range(0, max_y, grid_step):
            painter.drawLine(-max_x, y, max_x, y)
            painter.drawLine(-max_x, -y, max_x, -y)

        # Draw workspace boundary
        workspace_width = self.max_bounds_mm[0] * self.scale_factor
        workspace_height = self.max_bounds_mm[1] * self.scale_factor

        boundary = QRectF(
            -workspace_width / 2,
            -workspace_height / 2,
            workspace_width,
            workspace_height
        )

        boundary_pen = QPen(QColor("#222222"), 2)
        boundary_pen.setStyle(Qt.PenStyle.DashLine)
        painter.setPen(boundary_pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(boundary)

        # Draw X and Y axes
        painter.setPen(QPen(QColor("#ff5555"), 2))
        painter.drawLine(-max_x, 0, max_x, 0)

        painter.setPen(QPen(QColor("#50fa7b"), 2))
        painter.drawLine(0, -max_y, 0, max_y)

        # Draw coordinate points
        start_color = QColor(255, 0, 0)
        end_color = QColor(255, 255, 0)

        radius = 1.0

        # Draw optimized point groups
        for group, color in self.display_paths:
            point_pen = QPen(color, 2)
            point_pen.setCosmetic(True)

            painter.setPen(point_pen)
            painter.drawPoints(group)

        painter.restore()

        # Draw un-flipped text labels
        painter.setPen(QColor("#000000"))
        painter.setFont(QFont("SansSerif", 9))

        painter.drawText(int(cx + 6), int(cy - 6), "(0, 0)")
        painter.drawText(self.width() - 50, int(cy - 6), "+X (mm)")
        painter.drawText(int(cx + 6), 35, "+Y (mm)")

        # Calculate millimeter grid spacing
        step_mm = self.get_nice_grid_step(self.scale_factor)
        step_px = step_mm * self.scale_factor

        if step_px <= 0:
            return

        painter.setFont(QFont("SansSerif", 8))

        # Vertical grid lines and X labels
        num_x = int(cx / step_px)

        for i in range(-num_x, num_x + 1):
            if i == 0:
                continue

            x_screen = cx + (i * step_px)
            mm_val = i * step_mm

            painter.setPen(QPen(QColor(20, 20, 20, 25), 1))
            painter.drawLine(int(x_screen), 0, int(x_screen), self.height())

            painter.setPen(QColor("#000000"))
            painter.drawText(int(x_screen + 3), int(cy + 14), f"{mm_val:g}")

        # Horizontal grid lines and Y labels
        num_y = int(cy / step_px)

        for j in range(-num_y, num_y + 1):
            if j == 0:
                continue

            y_screen = cy - (j * step_px)
            mm_val = j * step_mm

            painter.setPen(QPen(QColor(20, 20, 20, 25), 1))
            painter.drawLine(0, int(y_screen), self.width(), int(y_screen))

            painter.setPen(QColor("#000000"))
            painter.drawText(int(cx + 6), int(y_screen - 3), f"{mm_val:g}")


if __name__ == "__main__":    
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    
    
    
    app.exec()

