#!/usr/bin/env python3

import sys
import threading
import rclpy
import json
from .map_page import MapPage
from modbus_interface.modbus_node import JoystickMotorControl, GEAR_RATIO, WHEEL_CIRCUMFERENCE_M
from sensor_msgs.msg import BatteryState  # Required for battery data
from PyQt5.QtWidgets import QFileDialog, QDialog, QGridLayout, QGroupBox
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QPushButton,
    QLabel, QStackedWidget, QHBoxLayout, QLineEdit, QListWidget, QMessageBox, QComboBox, QFrame
)
from PyQt5.QtGui import QPixmap, QFont
from PyQt5.QtCore import Qt, pyqtSignal, QObject

# Default U-turn duration (seconds)
DEFAULT_U_TURN_DURATION = 67.2

# --------------------- Battery Detail Popup Window ---------------------
class BatteryDetailDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("BMS Advanced Diagnostics")
        self.resize(550, 450)
        self.setStyleSheet("background-color: #121212; color: #E0E0E0;")
        
        main_layout = QVBoxLayout()

        # 1. Summary Group
        summary_group = QGroupBox("System Overview")
        summary_group.setStyleSheet("QGroupBox { border: 1px solid #333; margin-top: 10px; font-weight: bold; color: #2196F3; }")
        sum_layout = QGridLayout()
        self.lbl_soc = QLabel("SOC: --%")
        self.lbl_volt = QLabel("Voltage: --V")
        self.lbl_curr = QLabel("Current: --A")
        sum_layout.addWidget(self.lbl_soc, 0, 0)
        sum_layout.addWidget(self.lbl_volt, 0, 1)
        sum_layout.addWidget(self.lbl_curr, 0, 2)
        summary_group.setLayout(sum_layout)
        main_layout.addWidget(summary_group)

        # 2. Cell Voltage Grid
        cell_group = QGroupBox("Individual Cell Voltages")
        cell_group.setStyleSheet("QGroupBox { border: 1px solid #333; margin-top: 10px; font-weight: bold; color: #4CAF50; }")
        self.cell_grid = QGridLayout()
        self.cell_labels = []
        for i in range(16):  # Slots for up to 16 cells
            lbl = QLabel(f"C{i+1}: --")
            lbl.setStyleSheet("font-family: monospace; color: #AAA;")
            self.cell_grid.addWidget(lbl, i // 4, i % 4)
            self.cell_labels.append(lbl)
        cell_group.setLayout(self.cell_grid)
        main_layout.addWidget(cell_group)

        # 3. Temperature Group
        temp_group = QGroupBox("Thermal Sensors")
        temp_group.setStyleSheet("QGroupBox { border: 1px solid #333; margin-top: 10px; font-weight: bold; color: #FF9800; }")
        self.temp_layout = QHBoxLayout()
        self.temp_labels = []
        for i in range(4):
            lbl = QLabel(f"T{i+1}: --°C")
            self.temp_layout.addWidget(lbl)
            self.temp_labels.append(lbl)
        temp_group.setLayout(self.temp_layout)
        main_layout.addWidget(temp_group)

        btn_close = QPushButton("Close")
        btn_close.clicked.connect(self.hide)
        btn_close.setStyleSheet("background-color: #333; color: white; padding: 10px; border-radius: 5px;")
        main_layout.addWidget(btn_close)

        self.setLayout(main_layout)

    def update_ui(self, msg):
        self.lbl_soc.setText(f"SOC: {msg.percentage*100:.1f}%")
        self.lbl_volt.setText(f"Voltage: {msg.voltage:.2f}V")
        self.lbl_curr.setText(f"Current: {msg.current:.2f}A")

        for i, val in enumerate(msg.cell_voltage):
            if i < len(self.cell_labels):
                self.cell_labels[i].setText(f"C{i+1}: {val:.3f}V")
        
        for i, val in enumerate(msg.cell_temperature):
            if i < len(self.temp_labels):
                self.temp_labels[i].setText(f"T{i+1}: {val:.1f}°C")

# --------------------- Signal Worker for Thread Safety ---------------------
class BatterySignal(QObject):
    update_battery = pyqtSignal(object) # Passes the whole message object

# --------------------- Main Page ---------------------
class MainPage(QWidget):
    def __init__(self, stacked_widget):
        super().__init__()
        layout = QVBoxLayout()
        layout.setAlignment(Qt.AlignCenter)

        label = QLabel("Select Mode")
        label.setFont(QFont("Arial", 20, QFont.Bold))
        layout.addWidget(label)

        btn_manual = QPushButton("Manual Mode")
        btn_manual.setStyleSheet("background-color: #4CAF50; color: white; font-size: 16px; padding: 10px;")
        btn_manual.setFixedWidth(200)
        btn_manual.clicked.connect(lambda: stacked_widget.setCurrentIndex(1))
        layout.addWidget(btn_manual)

        btn_auto = QPushButton("Automation Mode")
        btn_auto.setStyleSheet("background-color: #2196F3; color: white; font-size: 16px; padding: 10px;")
        btn_auto.setFixedWidth(200)
        btn_auto.clicked.connect(lambda: stacked_widget.setCurrentIndex(2))
        layout.addWidget(btn_auto)

        btn_warehouse = QPushButton("Warehouse Mapping Mode")
        btn_warehouse.setStyleSheet("background-color: #6A1B9A; color: white; font-size: 16px; padding: 10px;")
        btn_warehouse.setFixedWidth(240)
        btn_warehouse.clicked.connect(lambda: stacked_widget.setCurrentIndex(3))
        layout.addWidget(btn_warehouse)

        self.setLayout(layout)

# --------------------- Manual Page ---------------------
class ManualPage(QWidget):
    def __init__(self, stacked_widget):
        super().__init__()
        layout = QVBoxLayout()
        layout.setAlignment(Qt.AlignCenter)

        label = QLabel("Joystick Control Active")
        label.setFont(QFont("Arial", 16, QFont.Bold))
        layout.addWidget(label)

        pixmap = QPixmap("joystick.png")
        img = QLabel()
        if not pixmap.isNull():
            img.setPixmap(pixmap.scaled(200, 200, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        else:
            img.setText("(joystick.png not found)")
        layout.addWidget(img)

        btn_back = QPushButton("Back")
        btn_back.setStyleSheet("background-color: #f44336; color: white; font-size: 14px; padding: 8px;")
        btn_back.setFixedWidth(150)
        btn_back.clicked.connect(lambda: stacked_widget.setCurrentIndex(0))
        layout.addWidget(btn_back)

        self.setLayout(layout)

# --------------------- Automation Page ---------------------
class AutomationPage(QWidget):
    def __init__(self, stacked_widget, run_callback):
        super().__init__()
        self.stacked_widget = stacked_widget
        self.run_callback = run_callback
        self.path = []

        layout = QVBoxLayout()
        layout.setAlignment(Qt.AlignTop)

        label = QLabel("Build Automation Path")
        label.setFont(QFont("Arial", 18, QFont.Bold))
        layout.addWidget(label)

        input_layout = QHBoxLayout()

        self.dist_input = QLineEdit()
        self.dist_input.setPlaceholderText("Distance (meters)")
        self.dist_input.setFixedWidth(150)
        self.dist_input.setStyleSheet("padding: 5px; font-size: 14px;")
        input_layout.addWidget(self.dist_input)

        self.delay_input = QLineEdit()
        self.delay_input.setPlaceholderText("Delay (seconds)")
        self.delay_input.setFixedWidth(150)
        self.delay_input.setStyleSheet("padding: 5px; font-size: 14px;")
        input_layout.addWidget(self.delay_input)

        layout.addLayout(input_layout)

        btn_layout = QHBoxLayout()
        btn_layout.setSpacing(10)

        actions = [
            ("Forward", "#4CAF50"), ("Backward", "#FF9800"),
            ("Left Turn", "#9C27B0"), ("Right Turn", "#03A9F4"),
            ("U-Turn Right", "#607D8B"), ("U-Turn Left", "#607D8B"),
        ]
        for action, color in actions:
            btn = QPushButton(action)
            btn.setStyleSheet(f"background-color: {color}; color: white; font-size: 14px; padding: 10px;")
            btn.setFixedWidth(120)
            btn.clicked.connect(lambda _, a=action: self.add_action(a))
            btn_layout.addWidget(btn)

        btn_delay = QPushButton("Time Delay")
        btn_delay.setStyleSheet("background-color: #795548; color: white; font-size: 14px; padding: 10px;")
        btn_delay.setFixedWidth(120)
        btn_delay.clicked.connect(lambda: self.add_action("Delay"))
        btn_layout.addWidget(btn_delay)

        layout.addLayout(btn_layout)

        self.path_list = QListWidget()
        self.path_list.setStyleSheet("font-size: 14px; padding: 5px;")
        layout.addWidget(self.path_list)

        btns = QHBoxLayout()
        btns.setSpacing(20)

        btn_run = QPushButton("Run Automation")
        btn_run.setStyleSheet("background-color: #2196F3; color: white; font-size: 14px; padding: 10px;")
        btn_run.clicked.connect(self.run)
        btn_run.setFixedWidth(130)
        btns.addWidget(btn_run)

        self.btn_save = QPushButton("Save Path")
        self.btn_save.setStyleSheet("background-color: #009688; color: white; font-size: 14px; padding: 10px;")
        self.btn_save.setEnabled(False)
        self.btn_save.setFixedWidth(130)
        self.btn_save.clicked.connect(self.save_path)
        btns.addWidget(self.btn_save)

        btn_open = QPushButton("Open Path")
        btn_open.setStyleSheet("background-color: #FFC107; color: white; font-size: 14px; padding: 10px;")
        btn_open.setFixedWidth(130)
        btn_open.clicked.connect(self.open_path)
        btns.addWidget(btn_open)

        layout.addLayout(btns)

        btn_back = QPushButton("Back")
        btn_back.setStyleSheet("background-color: #f44336; color: white; font-size: 14px; padding: 8px;")
        btn_back.setFixedWidth(100)
        btn_back.clicked.connect(lambda: stacked_widget.setCurrentIndex(0))
        layout.addWidget(btn_back, alignment=Qt.AlignCenter)

        self.setLayout(layout)

    def add_action(self, action):
        value = None 
        if action in ["Forward", "Backward"]:
            input_text = self.dist_input.text().strip()
            if not input_text:
                QMessageBox.warning(self, "Input Error", f"Enter a valid distance for {action}")
                return
            try:
                value = float(input_text)
                entry = f"{action} {value}m"
            except (ValueError, TypeError):
                QMessageBox.warning(self, "Input Error", "Distance must be a valid number.")
                return
        elif action == "Delay":
            input_text = self.delay_input.text().strip()
            if not input_text:
                QMessageBox.warning(self, "Input Error", f"Enter a valid time delay (seconds) for {action}")
                return
            try:
                value = float(input_text)
                entry = f"{action} {value}s"
            except (ValueError, TypeError):
                QMessageBox.warning(self, "Input Error", "Delay time must be a valid number.")
                return
        else: 
            entry = action
            value = None

        self.path.append((action, value))
        self.path_list.addItem(entry)
        self.btn_save.setEnabled(True)
    def run(self):
        if not self.path:
            QMessageBox.warning(self, "Error", "No actions added!")
            return
        self.run_callback(self.path)

    def save_path(self):
        if not self.path: return
        filename, _ = QFileDialog.getSaveFileName(self, "Save Path", "", "JSON Files (*.json)")
        if filename:
            with open(filename, "w") as f:
                json.dump(self.path, f)
            QMessageBox.information(self, "Saved", f"Path saved to {filename}")

    def open_path(self):
        filename, _ = QFileDialog.getOpenFileName(self, "Open Path", "", "JSON Files (*.json)")
        if filename:
            try:
                with open(filename, "r") as f:
                    self.path = json.load(f)
                self.path_list.clear()
                for action, val in self.path:
                    entry = f"{action} {val}m" if action in ["Forward", "Backward"] else (f"{action} {val}s" if action == "Delay" else action)
                    self.path_list.addItem(entry)
                self.btn_save.setEnabled(True)
            except Exception as e:
                QMessageBox.critical(self, "Error", f"Failed to open file:\n{e}")

# --------------------- Warehouse Mapping Page ---------------------
class WarehousePage(QWidget):
    def __init__(self, stacked_widget, node, run_callback):
        super().__init__()
        self.stacked_widget = stacked_widget
        self.node = node
        self.run_callback = run_callback

        layout = QVBoxLayout()
        label = QLabel("Warehouse Mapping Mode")
        label.setFont(QFont("Arial", 18, QFont.Bold))
        layout.addWidget(label)

        pix = QPixmap("warehouse_map.png")
        map_lbl = QLabel()
        if not pix.isNull():
            map_lbl.setPixmap(pix.scaled(600, 400, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        else:
            map_lbl.setText("(warehouse_map.png not found - using internal graph)")
        layout.addWidget(map_lbl)

        sel_layout = QHBoxLayout()
        sel_layout.addWidget(QLabel("Select Destination:"))
        self.dest_combo = QComboBox()
        self.dest_combo.addItem("Destination 1", "D1")
        self.dest_combo.addItem("Destination 2", "D2")
        self.dest_combo.addItem("Destination 3", "D3")
        sel_layout.addWidget(self.dest_combo)
        layout.addLayout(sel_layout)

        self.info_list = QListWidget()
        self.info_list.setFixedHeight(160)
        layout.addWidget(self.info_list)
        btn_layout = QHBoxLayout()
        btn_compute = QPushButton("Compute Shortest Path")
        btn_compute.clicked.connect(self.compute_and_show)
        btn_run = QPushButton("Run to Destination")
        btn_run.clicked.connect(self.run_to_destination)
        btn_layout.addWidget(btn_compute)
        btn_layout.addWidget(btn_run)
        layout.addLayout(btn_layout)

        btn_back = QPushButton("Back")
        btn_back.setStyleSheet("background-color: #f44336; color: white; font-size: 14px; padding: 8px;")
        btn_back.setFixedWidth(120)
        btn_back.clicked.connect(lambda: stacked_widget.setCurrentIndex(0))
        layout.addWidget(btn_back, alignment=Qt.AlignCenter)

        self.setLayout(layout)

        self.predefined_paths = {
            "D1": [("Forward", 2.0), ("Right Turn", None), ("Delay", 3.0), ("Forward", 1.0), ("U-Turn Left", None), ("Forward", 2.0)],
            "D2": [("Forward", 4.0), ("U-Turn Right", None), ("Forward", 1.0)],
            "D3": [("Left Turn", None), ("Forward", 2.0), ("Right Turn", None), ("Delay", 5.0), ("U-Turn Left", None)]
        }

    def compute_and_show(self):
        dest_key = self.dest_combo.currentData()
        actions = self.predefined_paths.get(dest_key)
        if not actions: return
        self.info_list.clear()
        self.info_list.addItem(f"Action sequence for {dest_key}:")
        for a, d in actions:
            display_str = f"  {a} {d}m" if a in ["Forward", "Backward"] else (f"  {a} {d}s" if a == "Delay" else f"  {a}")
            self.info_list.addItem(display_str)
        self.computed_actions = actions

    def run_to_destination(self):
        if not hasattr(self, "computed_actions") or not self.computed_actions:
            QMessageBox.warning(self, "Run Error", "No computed path. Click 'Compute Shortest Path' first.")
            return
        self.run_callback(self.computed_actions)
        map_page = MapPage(self.stacked_widget, self.node, self.computed_actions)
        self.stacked_widget.addWidget(map_page)
        self.stacked_widget.setCurrentWidget(map_page)
# --------------------- Main Window --------------------- #
class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("AMR Control Interface")
        self.resize(1000, 700)
        
        # Diagnostic Dialog Instance
        self.diag_popup = BatteryDetailDialog(self)

        # Main Vertical Layout
        layout = QVBoxLayout()

        # --- TOP HEADER BAR ---
        header_layout = QHBoxLayout()
        
        # Obstacle Section
        obs_layout = QVBoxLayout()
        obs_label = QLabel("Obstacle Avoidance Method")
        obs_label.setFont(QFont("Arial", 10, QFont.Bold))
        self.obstacle_combo = QComboBox()
        self.obstacle_combo.addItem("Stop & Resume", 1)
        self.obstacle_combo.addItem("Detour After 5s", 2)
        obs_layout.addWidget(obs_label)
        obs_layout.addWidget(self.obstacle_combo)
        header_layout.addLayout(obs_layout)

        header_layout.addStretch()

        # UPDATED: Battery Details Button
        self.btn_battery_details = QPushButton("🔋 Battery: --%")
        self.btn_battery_details.setFixedWidth(200)
        self.btn_battery_details.setStyleSheet("""
            QPushButton {
                background-color: #333; color: white; border-radius: 15px; 
                padding: 10px; font-weight: bold; border: 2px solid #555;
            }
            QPushButton:hover { background-color: #444; border-color: #2196F3; }
        """)
        self.btn_battery_details.clicked.connect(self.diag_popup.show)
        header_layout.addWidget(self.btn_battery_details)

        layout.addLayout(header_layout)

        self.stacked_widget = QStackedWidget()
        self.main_page = MainPage(self.stacked_widget)
        self.manual_page = ManualPage(self.stacked_widget)
        self.auto_page = AutomationPage(self.stacked_widget, self.run_automation)
        self.warehouse_page_placeholder = QWidget()

        self.stacked_widget.addWidget(self.main_page)
        self.stacked_widget.addWidget(self.manual_page)
        self.stacked_widget.addWidget(self.auto_page)
        self.stacked_widget.addWidget(self.warehouse_page_placeholder)
        layout.addWidget(self.stacked_widget)
        self.setLayout(layout)

        # ROS 2 Initialization
        if not rclpy.ok():
            rclpy.init()
        
        self.node = JoystickMotorControl(mode="manual")
        self.node.obstacle_method = self.obstacle_combo.currentData()
        self.obstacle_combo.currentIndexChanged.connect(self.update_obstacle_method)

        # Battery Signal and Subscriber
        self.battery_sig = BatterySignal()
        self.battery_sig.update_battery.connect(self.update_battery_ui)
        self.battery_sub = self.node.create_subscription(
            BatteryState,
            'battery_state',
            self.battery_callback,
            10
        )
        self.warehouse_page = WarehousePage(self.stacked_widget, self.node, self.run_automation)
        self.stacked_widget.removeWidget(self.warehouse_page_placeholder)
        self.stacked_widget.addWidget(self.warehouse_page)

        self.spin_thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.spin_thread.start()

    def battery_callback(self, msg):
        # Emit the whole message to the UI thread
        self.battery_sig.update_battery.emit(msg)

    def update_battery_ui(self, msg):
            percentage = msg.percentage * 100.0
            voltage = msg.voltage
            
            # 1. Determine Color based on percentage
            if percentage > 80: status_color = "#4CAF50"
            elif percentage > 20: status_color = "#FF9800"
            else: status_color = "#f44336"

            # 2. Update Main Button Text and Style
            self.btn_battery_details.setText(f"🔋 Battery: {percentage:.1f}%")
            self.btn_battery_details.setStyleSheet(f"""
                QPushButton {{
                    background-color: #333; color: white; border-radius: 15px; 
                    padding: 10px; font-weight: bold; border: 2px solid {status_color};
                }}
            """)
            
            # 3. Update the Detailed Popup if it is open
            if self.diag_popup.isVisible():
                self.diag_popup.update_ui(msg)
            
            # 4. Critical Warning
            if percentage < 15:
                self.node.get_logger().warn(f"Critical Battery Level: {percentage:.1f}%")

    def update_obstacle_method(self):
        self.node.obstacle_method = self.obstacle_combo.currentData()
        self.node.get_logger().info(f"Obstacle avoidance mode set to: {self.node.obstacle_method}")

    def run_automation(self, path):
        if not path:
            QMessageBox.warning(self, "Run Error", "Empty path provided.")
            return
        t = threading.Thread(target=self._execute_path_thread, args=(path,), daemon=True)
        t.start()
        try:
            self.map_page = MapPage(self.stacked_widget, self.node, path)
            self.stacked_widget.addWidget(self.map_page)
            self.stacked_widget.setCurrentWidget(self.map_page)
        except Exception: pass

    def _execute_path_thread(self, path):
        for action, val in path:
            if not rclpy.ok(): break
            while getattr(self.node, "motion_paused", False) and rclpy.ok():
                threading.Event().wait(0.1)
            try:
                if action == "Forward": self.node.move_forward_distance(float(val))
                elif action == "Backward": self.node.move_backward_distance(float(val))
                elif action == "Left Turn": self.node.perform_perfect_turn(left=True)
                elif action == "Right Turn": self.node.perform_perfect_turn(left=False)
                elif action == "U-Turn Left":
                    self.node.perform_u_turn(left=True, duration_sec=float(val) if val else DEFAULT_U_TURN_DURATION)
                elif action == "U-Turn Right":
                    self.node.perform_u_turn(left=False, duration_sec=float(val) if val else DEFAULT_U_TURN_DURATION)
                elif action == "Delay": self.node.execute_delay(float(val))
                threading.Event().wait(0.2)
            except Exception: continue

def main():
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()