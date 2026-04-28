#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import threading

try:
    import speech_recognition as sr
    HAS_SR = True
except ImportError:
    HAS_SR = False

class VoiceControlNode(Node):
    def __init__(self):
        super().__init__('voice_control_node')
        self.pub_voice = self.create_publisher(String, '/voice_commands', 10)
        
        self.get_logger().info('Voice Ecosystem Online. Listening...')
        
        self.recognizer = None
        self.mic = None
        
        if HAS_SR:
            try:
                self.recognizer = sr.Recognizer()
                self.mic = sr.Microphone()
                
                # Setup background spinning thread checking audio arrays explicitly
                self.thread = threading.Thread(target=self.listen_loop, daemon=True)
                self.thread.start()
            except Exception as e:
                self.get_logger().warn(f"Microphone binding failed. (ALSA/Docker limits?): {str(e)}")
                self.start_mock_loop()
        else:
            self.get_logger().warn("SpeechRecognition missing! Operating in mock architecture.")
            self.start_mock_loop()

    def start_mock_loop(self):
        self.timer = self.create_timer(3.0, self.mock_publisher)
        self.mock_index = 0
        self.mock_sequence = ["BASE UP", "STOP", "NONE", "ROTATE SHOULDER"]

    def mock_publisher(self):
        msg = String()
        msg.data = self.mock_sequence[self.mock_index]
        self.pub_voice.publish(msg)
        self.mock_index = (self.mock_index + 1) % len(self.mock_sequence)

    def listen_loop(self):
        while rclpy.ok():
            try:
                with self.mic as source:
                    self.recognizer.adjust_for_ambient_noise(source, duration=0.5)
                    audio = self.recognizer.listen(source, timeout=2.0, phrase_time_limit=3.0)
                
                text = self.recognizer.recognize_google(audio).upper()
                self.get_logger().info(f"VOICE PREDICTED: {text}")
                
                msg = String()
                msg.data = text
                self.pub_voice.publish(msg)
                
            except sr.WaitTimeoutError:
                pass
            except sr.UnknownValueError:
                pass
            except Exception as e:
                pass

def main(args=None):
    rclpy.init(args=args)
    node = VoiceControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
