
import socket
import sys
import time
import select

HOST = '192.168.1.150'
PORT = 50001
LOCAL_PORT = 55000  # Gazebo usually listens on 55000, so let's bind to that or let OS pick and see if we get reply.
# Actually, the agent sends back to the *source* ip:port. So if we send from an ephemeral port, it should reply to that.
# However, Gazebo logic in agent sends to 55000 specifically in one place, but for loopback I implemented `sendto(..., src_addr)`.
# So it should reply to whatever port we send from.

def test_udp_echo():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(2.0)
    
    # Optional: Bind to 55000 if we want to mimic Gazebo exactly, but might conflict if Gazebo is running.
    # For now, let's just use ephemeral.
    
    print(f"Sending to {HOST}:{PORT}...")
    
    for i in range(5):
        msg = f"Ping {i} from PC {time.time()}"
        data = msg.encode('utf-8')
        try:
            sock.sendto(data, (HOST, PORT))
            print(f"Sent: {msg}")
            
            ready = select.select([sock], [], [], 2.0)
            if ready[0]:
                resp, addr = sock.recvfrom(2048)
                print(f"Received from {addr}: {resp.decode('utf-8', errors='replace')}")
            else:
                print("Timeout waiting for echo.")
                
        except Exception as e:
            print(f"Error: {e}")
        
        time.sleep(1)

if __name__ == "__main__":
    test_udp_echo()
