import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from dalybms import DalyBMS

class DalyBatteryNode(Node):
    def __init__(self):
        super().__init__('daly_battery_node')
        self.publisher_ = self.create_publisher(BatteryState, 'battery_state', 10)
        self.bms = DalyBMS()
        
        try:
            # Confirming USB0 based on your last success
            self.bms.connect(device='/dev/ttyUSB0')
            self.get_logger().info('Daly BMS connected on /dev/ttyUSB0')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to BMS: {e}')

        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        try:
            # 1. Fetch SOC/General Data
            soc_data = self.bms.get_soc()
            
            # 2. Fetch Individual Cell Voltages (Returns a dict or list)
            cells = self.bms.get_cell_voltages()
            
            # 3. Fetch Temperatures (Returns a dict or list)
            temps = self.bms.get_temperatures()

            if soc_data:
                msg = BatteryState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.percentage = float(soc_data['soc_percent']) / 100.0
                msg.voltage = float(soc_data['total_voltage'])
                msg.current = float(soc_data['current'])
                msg.power_supply_technology = 4 # LiFePO4
                
                # Attach Cell Voltages
                if cells:
                    # The library usually returns cells as a list or dict of voltages
                    # converting to list of floats for ROS message
                    msg.cell_voltage = [float(v) for v in cells.values()] if isinstance(cells, dict) else [float(v) for v in cells]
                
                # Attach Temperatures
                if temps:
                    msg.cell_temperature = [float(t) for t in temps.values()] if isinstance(temps, dict) else [float(t) for t in temps]

                self.publisher_.publish(msg)

                # --- Detailed Console Output ---
                cell_str = ", ".join([f"C{i+1}:{v}V" for i, v in enumerate(msg.cell_voltage)])
                temp_str = ", ".join([f"T{i+1}:{t}°C" for i, t in enumerate(msg.cell_temperature)])
                
                self.get_logger().info(f"SOC: {soc_data['soc_percent']}% | {cell_str}")
                self.get_logger().info(f"Temps: {temp_str}")

        except Exception as e:
            self.get_logger().error(f'Error polling BMS: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = DalyBatteryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()