import socket
import struct
import cv2
import numpy as np
import time
import av

# Configuration
UDP_IP = "0.0.0.0"
UDP_PORT = 7556
MAGIC = b'VRLI'

class H264Decoder:
    def __init__(self):
        # Initialize decoder
        self.codec = av.CodecContext.create('h264', 'r')
        # Standard settings for low latency
        self.codec.thread_type = 'AUTO'
        # Some versions of PyAV might use different ways to set flags,
        # so we'll use options for better compatibility.
        self.codec.options = {
            'flags': 'low_delay',
            'tune': 'zerolatency'
        }

    def decode(self, data):
        try:
            # parse() splits the stream into packets
            packets = self.codec.parse(data)
            for packet in packets:
                frames = self.codec.decode(packet)
                for frame in frames:
                    # Convert frame to BGR for OpenCV
                    yield frame.to_ndarray(format='bgr24')
        except Exception:
            # Ignore errors during initial sync or packet loss
            pass

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)

    print(f"Listening for H.264 stream on port {UDP_PORT}...")

    decoder = H264Decoder()
    video_fragments = {}
    last_fps_time = time.time()
    frame_count = 0

    try:
        while True:
            data, addr = sock.recvfrom(65535)
            if len(data) < 14: continue

            magic, type_id, frame_id, eye, total, index = struct.unpack('<4sBI B H H', data[:14])
            if magic != MAGIC or type_id != 1: continue

            if frame_id not in video_fragments:
                video_fragments[frame_id] = {"total": total, "chunks": {}}

            video_fragments[frame_id]["chunks"][index] = data[14:]

            if len(video_fragments[frame_id]["chunks"]) == total:
                # Assemble frame
                frame_data = b"".join(video_fragments[frame_id]["chunks"][i] for i in range(total))
                del video_fragments[frame_id]

                # Decode and display
                for img in decoder.decode(frame_data):
                    frame_count += 1
                    cv2.imshow("LightVR 60FPS Debug", img)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        return

                # Periodic FPS print
                if time.time() - last_fps_time > 1.0:
                    print(f"Current Receive FPS: {frame_count}")
                    frame_count = 0
                    last_fps_time = time.time()

            # Cleanup logic
            if len(video_fragments) > 30:
                oldest = min(video_fragments.keys())
                if frame_id - oldest > 10:
                    del video_fragments[oldest]

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        sock.close()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
