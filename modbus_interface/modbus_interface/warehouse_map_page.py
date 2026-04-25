# map_page.py

from PyQt5.QtWidgets import QWidget, QVBoxLayout, QPushButton, QLabel, QHBoxLayout, QSizePolicy
from PyQt5.QtGui import QPainter, QColor, QPen, QFont
from PyQt5.QtCore import Qt, QPoint, QSize, QTimer # QTimer added for simulated movement
from .warehouse_graph import WAREHOUSE_GRAPH, START_NODE

# --- MAP COORDINATES (derived from the sketch grid) ---
# Coordinates are scaled to fit a typical window (e.g., 600x600 drawing area)
# (X_coord, Y_coord)

NODE_COORDS = {
    # Top Row
    'P5': (100, 100),   # Top Left Corner
    'P1': (200, 100),   # 2M right of P5
    'H': (300, 100),    # 1M right of P1 (Home)
    'P2': (400, 100),   # 1M right of H
    'P3': (500, 100),   # 1M right of P2
    
    # Mid-Top Intersections (Below H)
    'Int1': (300, 200), # 2M below H
    
    # Mid Row
    'Int3': (200, 300), # 1M left of Int2
    'Int2': (300, 400), # 2M below Int1
    
    # Destinations & Bottom Corners
    'Des1': (200, 500), # 2M below Int3
    'Des2': (400, 400), # 2M right of Int2
    'Charging Station': (500, 300), # 2M below P3
    
    # Bottom Left Corner
    'P4': (100, 500),   # 1M left of Des1
}

class MapPage(QWidget):
    def __init__(self, stacked_widget, node_path=None, total_distance=0.0):
        super().__init__()
        self.stacked_widget = stacked_widget
        self.node_path = node_path if node_path else []
        self.total_distance = total_distance
        
        self.node_size = 15
        self.robot_size = 20
        self.current_position = START_NODE 
        self.path_step_index = 0
        
        # QTimer for simulated movement
        self.move_timer = QTimer(self)
        self.move_timer.timeout.connect(self.simulate_movement)

        main_layout = QVBoxLayout(self)
        main_layout.setAlignment(Qt.AlignTop)

        # Control Panel
        control_layout = QHBoxLayout()
        control_layout.setContentsMargins(10, 10, 10, 10)
        
        self.status_label = QLabel(
            f"Route: {' -> '.join(self.node_path) if self.node_path else 'N/A'} | "
            f"Distance: {self.total_distance:.2f}m | Status: Waiting"
        )
        self.status_label.setFont(QFont("Arial", 12))
        control_layout.addWidget(self.status_label)

        btn_back = QPushButton("Back to Selection")
        btn_back.setStyleSheet("background-color: #f44336; color: white; font-size: 14px; padding: 8px;")
        btn_back.clicked.connect(self.go_back) 
        control_layout.addWidget(btn_back)
        
        main_layout.addLayout(control_layout)
        
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def sizeHint(self):
        """Forces the widget to request a minimum size for drawing."""
        return QSize(650, 650)
    
    def go_back(self):
        """Stops simulation and returns to the warehouse page."""
        self.move_timer.stop()
        self.stacked_widget.setCurrentIndex(3)
        self.current_position = START_NODE # Reset position for the next calculation

    def start_simulation(self):
        """Starts the simulated movement along the calculated path."""
        if len(self.node_path) < 2:
            return
            
        self.path_step_index = 0
        self.current_position = self.node_path[0]
        self.status_label.setText(self.status_label.text().replace("Status: Waiting", "Status: Moving..."))
        
        # Start the timer to move the robot every 1000ms (1 second)
        self.move_timer.start(1000) 
        self.update() # Initial drawing

    def simulate_movement(self):
        """Moves the robot to the next node in the path."""
        self.path_step_index += 1
        
        if self.path_step_index < len(self.node_path):
            self.current_position = self.node_path[self.path_step_index]
            self.status_label.setText(
                self.status_label.text().rsplit('|', 1)[0] + 
                f"| Status: Moving to {self.current_position}"
            )
            self.update() # Redraw the map with the new position
        else:
            self.move_timer.stop()
            self.status_label.setText(
                self.status_label.text().rsplit('|', 1)[0] + 
                f"| Status: Reached Destination ({self.current_position}) ✅"
            )

    def paintEvent(self, event):
        """Draws the warehouse map, paths, and robot position."""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        # 1. Draw all connections (light gray/background paths)
        painter.setPen(QPen(QColor(200, 200, 200), 4))
        for node, neighbors in WAREHOUSE_GRAPH.items():
            start_coord = NODE_COORDS.get(node)
            if start_coord:
                for neighbor, _, _ in neighbors:
                    end_coord = NODE_COORDS.get(neighbor)
                    # Draw line once per segment 
                    if end_coord and node < neighbor: 
                        painter.drawLine(QPoint(*start_coord), QPoint(*end_coord))

        # 2. Highlight the shortest path (Blue)
        if self.node_path and len(self.node_path) > 1:
            painter.setPen(QPen(QColor(0, 150, 255), 6, Qt.SolidLine))
            for i in range(len(self.node_path) - 1):
                start_node = self.node_path[i]
                end_node = self.node_path[i+1]
                start_coord = NODE_COORDS.get(start_node)
                end_coord = NODE_COORDS.get(end_node)
                if start_coord and end_coord:
                    painter.drawLine(QPoint(*start_coord), QPoint(*end_coord))
        
        # 3. Draw all nodes and labels
        for node, coord in NODE_COORDS.items():
            # Set brush based on node type
            if node.startswith('Des'):
                painter.setBrush(QColor(255, 99, 71)) # Destination - red/orange
            elif node == START_NODE:
                painter.setBrush(QColor(60, 179, 113)) # Home - green
            else:
                painter.setBrush(QColor(100, 100, 100)) # Intersection - gray

            painter.setPen(Qt.NoPen)
            painter.drawEllipse(coord[0] - self.node_size//2, coord[1] - self.node_size//2, self.node_size, self.node_size)
            
            # Draw the label
            painter.setFont(QFont("Arial", 10))
            painter.setPen(QColor(0, 0, 0))
            painter.drawText(coord[0] + self.node_size, coord[1] + self.node_size // 3, node)

        # 4. Draw the Robot's Current Position (Bright Red Circle/Square)
        current_coord = NODE_COORDS.get(self.current_position)
        if current_coord:
            painter.setBrush(QColor(255, 0, 0)) # Red
            painter.drawRect(current_coord[0] - self.robot_size//2, current_coord[1] - self.robot_size//2, self.robot_size, self.robot_size)