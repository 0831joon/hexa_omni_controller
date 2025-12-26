#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from tkinter import Tk, Button
import threading

class UIController(Node):
    def __init__(self):
        super().__init__('ui_controller')
        self.publisher_ = self.create_publisher(Int32, 'ui_command', 10)
        self.get_logger().info('UI Controller Node Initialized')

        # Tkinter GUI 설정
        self.root = Tk()
        self.root.title("UI Controller")

        # 창 크기 설정
        self.root.configure(bg="white")
        self.root.geometry("550x500")  # 예: 600x400 크기의 창
        self.root.wm_attributes("-topmost", 1)  # "Always on top" 설정

        # 버튼 생성 및 위치 지정
        kill_button = Button(self.root, text="Emergency\n\n!!Kill Switch!!", command=lambda: self.publish_message(1,"kill"), font=("Arial", 14, "bold"), bg="red", fg="blue")
        kill_button.place(x=375, y=165, width=150, height=220)

        offboard_button = Button(self.root, text="Offboard", command=lambda: self.publish_message(2, "offboard"), font=("Arial", 14))
        offboard_button.place(x=25, y=25, width=150, height=50)

        arming_button = Button(self.root, text="Arming", command=lambda: self.publish_message(3, "arming"), font=("Arial", 14))
        arming_button.place(x=200, y=25, width=150, height=50)

        takeoff_button = Button(self.root, text="Takeoff", command=lambda: self.publish_message(4, "takeoff"), font=("Arial", 14))
        takeoff_button.place(x=375, y=25, width=150, height=50)

        # disarming_button = Button(self.root, text="Disarming", command=lambda: self.publish_message(5, "disarming"), font=("Arial", 14))
        # disarming_button.place(x=200, y=65, width=150, height=35)

        forward_button = Button(self.root, text="Forward", command=lambda: self.publish_message(11, "forward"), font=("Arial", 13), bg="lightyellow")
        forward_button.place(x=145, y=165, width=100, height=50)

        backward_button = Button(self.root, text="Backward", command=lambda: self.publish_message(12, "backward"), font=("Arial", 13), bg="lightyellow")
        backward_button.place(x=85, y=335, width=220, height=50)

        left_button = Button(self.root, text="Left", command=lambda: self.publish_message(13, "Left"), font=("Arial", 13), bg="lightyellow")
        left_button.place(x=85, y=225, width=50, height=100)

        right_button = Button(self.root, text="Right", command=lambda: self.publish_message(14, "Right"), font=("Arial", 13), bg="lightyellow")
        right_button.place(x=255, y=225, width=50, height=100)

        up_button = Button(self.root, text="Up", command=lambda: self.publish_message(15, "Up"), font=("Arial", 13), bg="cyan")
        up_button.place(x=145, y=225, width=100, height=45)

        down_button = Button(self.root, text="Down", command=lambda: self.publish_message(16, "Down"), font=("Arial", 13), bg="cyan")
        down_button.place(x=145, y=280, width=100, height=45)
    
        roll_plus_button = Button(self.root, text="Roll +\n(⤸)", command=lambda: self.publish_message(21, "Roll Plus"), font=("Arial", 11), bg="lightblue")
        roll_plus_button.place(x=315, y=165, width=50, height=220)

        roll_minus_button = Button(self.root, text="Roll -\n(⤹)", command=lambda: self.publish_message(22, "Roll Minus"), font=("Arial", 11), bg="lightblue")
        roll_minus_button.place(x=25, y=165, width=50, height=220)

        pitch_plus_button = Button(self.root, text="Pitch +", command=lambda: self.publish_message(23, "Pitch Plus"), font=("Arial", 11), bg="lightblue")
        pitch_plus_button.place(x=85, y=105, width=220, height=50)

        pitch_minus_button = Button(self.root, text="Pitch - ", command=lambda: self.publish_message(24, "Pitch Minus"), font=("Arial", 11), bg="lightblue")
        pitch_minus_button.place(x=85, y=395, width=220, height=50)

        yaw_cw_button = Button(self.root, text="CW\n(↷)", command=lambda: self.publish_message(25, "Yaw Plus(CW)"), font=("Arial", 11), bg="lightgray")
        yaw_cw_button.place(x=255, y=165, width=50, height=50)

        yaw_ccw_button = Button(self.root, text="CCW\n(↶)", command=lambda: self.publish_message(26, "Yaw Minus(CCW)"), font=("Arial", 11), bg="lightgray")
        yaw_ccw_button.place(x=85, y=165, width=50, height=50)



    def publish_message(self, data, data_name):
        msg = Int32()
        msg.data = data
        self.publisher_.publish(msg)
        self.get_logger().info(f'{data_name} command sent')

    def run(self):
        self.root.mainloop()

def spin_node(node):
    """별도의 스레드에서 rclpy.spin() 실행"""
    rclpy.spin(node)

def main(args=None):
    rclpy.init(args=args)
    node = UIController()

    # rclpy.spin()을 별도의 스레드에서 실행
    spin_thread = threading.Thread(target=spin_node, args=(node,), daemon=True)
    spin_thread.start()

    try:
        node.run()  # Tkinter GUI 실행
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt (Ctrl+C) detected.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()