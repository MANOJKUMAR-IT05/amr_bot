from PyQt5.QtWidgets import QWidget, QVBoxLayout, QPushButton, QGraphicsScene, QGraphicsView, QGraphicsPixmapItem, QGraphicsLineItem
from PyQt5.QtGui import QPixmap, QPen, QColor
from PyQt5.QtCore import Qt, QTimer
import math
import os



def normalize_angle(a):
    """Normalize angle to [-pi, pi]."""
    a = (a + math.pi) % (2*math.pi) - math.pi
    return a


class MapPage(QWidget):
    def __init__(self, parent, node, path_points, encoder_frame_mode='auto'):
        super().__init__(parent)
        self.node = node
        self.path_points = path_points
        self.parent_widget = parent
        self.scale = 50 # pixels per meter (adjust to taste)
        self.trace_path = [] # Encoder / integration state
        self.enc0 = None
        self.prev_enc = None
        self.global_pose = [0.0, 0.0, 0.0] # x, y, yaw in map coordinates
        self.encoder_frame_mode = encoder_frame_mode
        self.auto_detect_samples = 0
        self.auto_detect_robot_votes = 0
        self.auto_detect_world_votes = 0
        self.auto_detect_done = (encoder_frame_mode != 'auto') # thresholds
        self.reset_dist_threshold = 1.0
        self.reset_angle_threshold = 2.0
        self.auto_detect_samples_needed = 8
        self.small_lateral_threshold = 0.02
        


        # --- Setup UI ---
        layout = QVBoxLayout()
        self.setLayout(layout)
        self.scene = QGraphicsScene()
        self.scene.setSceneRect(-400, -400, 1200, 1200)
        self.view = QGraphicsView(self.scene)
        layout.addWidget(self.view)
        btn_back = QPushButton("⬅ Back")
        btn_back.clicked.connect(self._go_back)
        layout.addWidget(btn_back)


        # Load robot image
        current_dir = os.path.dirname(os.path.abspath(__file__))
        car_image_path = os.path.join(current_dir, "car.png")
        if os.path.exists(car_image_path):
            self.car_pixmap = QPixmap(car_image_path)
        else:
            self.car_pixmap = QPixmap(30, 50)
            self.car_pixmap.fill(Qt.red)
        self.robot_item = QGraphicsPixmapItem(self.car_pixmap)
        self.robot_item.setTransformOriginPoint(self.car_pixmap.width()/2, self.car_pixmap.height()/2)
        self.scene.addItem(self.robot_item)


        # --- Precompute path segments ---
        self.segments = self._generate_segments()
        self._draw_map_path()


        # Current segment index
        self.current_segment_idx = 0
        self.segment_progress = 0.0 # meters along current segment


        # Pen for trace
        self.trace_pen = QPen(QColor(0, 100, 255), 3)


        # Timer to update robot pose from encoders
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update_from_encoders)
        self.timer.start(100)


    def _go_back(self):
        if self.parent_widget:
            self.parent_widget.setCurrentIndex(2)


    def _generate_segments(self):
        """Generate path segments with start/end coordinates and yaw for each action."""
        x, y, theta = 0.0, 0.0, 0.0
        segments = []
        for action, val in self.path_points:
            a_type = action.lower()
            dist = float(val) if val is not None else 0.0
            start = (x, y)
            start_theta = theta
            if a_type == "forward":
                x += dist * math.cos(theta)
                y += dist * math.sin(theta)
                segments.append({'type':'forward', 'start':start, 'end':(x,y), 'yaw':theta})
            elif a_type == "backward":
                x -= dist * math.cos(theta)
                y -= dist * math.sin(theta)
                segments.append({'type':'backward', 'start':start, 'end':(x,y), 'yaw':theta})
            elif a_type == "left turn":
                theta += math.pi/2
                theta = theta % (2*math.pi)
                segments.append({'type':'left turn', 'start':start, 'end':start, 'yaw':theta})
            elif a_type == "right turn":
                theta -= math.pi/2
                theta = theta % (2*math.pi)
                segments.append({'type':'right turn', 'start':start, 'end':start, 'yaw':theta})
        return segments


    def _draw_map_path(self):
        pen = QPen(QColor(180, 180, 180), 2)
        for seg in self.segments:
            x1, y1 = seg['start']
            x2, y2 = seg['end']
            line = QGraphicsLineItem(x1*self.scale, -y1*self.scale, x2*self.scale, -y2*self.scale)
            line.setPen(pen)
            self.scene.addItem(line)

    def _update_from_encoders(self):
        if not self.node or self.current_segment_idx >= len(self.segments):
            return
        try:
            enc_x, enc_y, enc_yaw = self.node.get_robot_pose() # meters, meters, radians
        except Exception:
            return
        if self.enc0 is None:
            self.enc0 = (enc_x, enc_y, enc_yaw)
            self.prev_enc = (enc_x, enc_y, enc_yaw)
            self.global_pose = [0.0, 0.0, 0.0]
            self.robot_item.setPos(-self.car_pixmap.width()/2, -self.car_pixmap.height()/2)
            self.robot_item.setRotation(-math.degrees(self.global_pose[2]))
            self.trace_path.append((0.0, 0.0))
            return
        prev_x, prev_y, prev_yaw = self.prev_enc
        dx_enc = enc_x - prev_x
        dy_enc = enc_y - prev_y
        d_yaw_enc = normalize_angle(enc_yaw - prev_yaw)


        # Auto-detect encoder frame
        if not self.auto_detect_done:
            if abs(dy_enc) < self.small_lateral_threshold and abs(dx_enc) > 1e-6:
                self.auto_detect_robot_votes += 1
            else:
                self.auto_detect_world_votes += 1
            self.auto_detect_samples += 1
            if self.auto_detect_samples >= self.auto_detect_samples_needed:
                if self.auto_detect_robot_votes > self.auto_detect_world_votes:
                    self.encoder_frame_mode = 'robot'
                else:
                    self.encoder_frame_mode = 'world'
                self.auto_detect_done = True


        # Detect encoder jump/reset
        if abs(dx_enc) > self.reset_dist_threshold or abs(dy_enc) > self.reset_dist_threshold or abs(d_yaw_enc) > self.reset_angle_threshold:
            self.prev_enc = (enc_x, enc_y, enc_yaw)
            return


        # --- Compute delta in meters along current segment ---
        segment = self.segments[self.current_segment_idx]
        seg_type = segment['type']
        if self.encoder_frame_mode == 'world':
            move_dx = dx_enc
            move_dy = dy_enc
            d_yaw = d_yaw_enc
        else: # robot-local to world
            gx, gy, gyaw = self.global_pose
            move_dx = math.cos(gyaw) * dx_enc - math.sin(gyaw) * dy_enc
            move_dy = math.sin(gyaw) * dx_enc + math.cos(gyaw) * dy_enc
            d_yaw = d_yaw_enc


        gx, gy, gyaw = self.global_pose


        # Handle action-based movement
        if seg_type in ('forward','backward'):
            # Compute segment vector
            sx, sy = segment['start']
            ex, ey = segment['end']
            seg_vec_x = ex - sx
            seg_vec_y = ey - sy
            seg_length = math.hypot(seg_vec_x, seg_vec_y)
            if seg_length < 1e-6: # zero-length segment
                self.current_segment_idx += 1
                return
            # Compute movement distance along segment
            move_dist = math.hypot(move_dx, move_dy)
            if seg_type == 'backward':
                move_dist = -move_dist
            self.segment_progress += move_dist
            if self.segment_progress >= seg_length:
                # move to segment end
                new_gx, new_gy = ex, ey
                self.global_pose = [new_gx, new_gy, gyaw]
                self._draw_trace(gx, gy, new_gx, new_gy)
                self.current_segment_idx += 1
                self.segment_progress = 0.0
            else:
                # move proportionally along segment
                ratio = self.segment_progress / seg_length
                new_gx = sx + seg_vec_x * ratio
                new_gy = sy + seg_vec_y * ratio
                self._draw_trace(gx, gy, new_gx, new_gy)
                self.global_pose = [new_gx, new_gy, gyaw]
        elif seg_type in ('left turn', 'right turn'):
            # Rotate in place towards target yaw
            target_yaw = segment['yaw']
            angle_diff = normalize_angle(target_yaw - gyaw)
            self.global_pose[2] = gyaw + angle_diff
            self.current_segment_idx += 1 # turn completed immediately (can smooth if needed)
            new_gx, new_gy = gx, gy


        # Update robot graphics
        self.robot_item.setPos(new_gx*self.scale - self.car_pixmap.width()/2, -new_gy*self.scale - self.car_pixmap.height()/2)
        self.robot_item.setRotation(-math.degrees(self.global_pose[2]))


        # Save previous encoder state
        self.prev_enc = (enc_x, enc_y, enc_yaw)

    def _draw_trace(self, gx, gy, new_gx, new_gy):
        line = QGraphicsLineItem(gx*self.scale, -gy*self.scale, new_gx*self.scale, -new_gy*self.scale)
        line.setPen(self.trace_pen)
        self.scene.addItem(line)
        self.trace_path.append((new_gx, new_gy))


    def set_encoder_frame_mode(self, mode):
        assert mode in ('auto', 'robot', 'world')
        self.encoder_frame_mode = mode
        self.auto_detect_done = (mode != 'auto')
