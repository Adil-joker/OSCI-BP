"""
Quick diagnostic: verifies that COM6 <-> COM7 are actually paired by com0com.
Run this BEFORE starting app.py or the simulator.
"""
import serial
import time

def test_pair(tx_port, rx_port, baud=9600):
    print(f"\n--- Testing {tx_port} → {rx_port} ---")
    try:
        tx = serial.Serial(tx_port, baud, timeout=1)
        print(f"  Opened {tx_port}: OK")
    except Exception as e:
        print(f"  FAIL opening {tx_port}: {e}")
        return False
    try:
        rx = serial.Serial(rx_port, baud, timeout=1)
        print(f"  Opened {rx_port}: OK")
    except Exception as e:
        print(f"  FAIL opening {rx_port}: {e}")
        tx.close()
        return False

    msg = b"HANDSHAKE:REQ\n"
    tx.write(msg)
    time.sleep(0.3)
    received = rx.read(rx.in_waiting or 1)
    print(f"  Sent from {tx_port}: {msg!r}")
    print(f"  Read at  {rx_port}: {received!r}")

    tx.close()
    rx.close()
    if msg.strip() in received:
        print(f"  RESULT: PASS — data flows {tx_port} → {rx_port}")
        return True
    else:
        print(f"  RESULT: FAIL — nothing arrived at {rx_port}")
        return False

print("=" * 50)
print("com0com COM port pair diagnostic")
print("=" * 50)

ok1 = test_pair("COM7", "COM6")   # app.py → simulator direction
ok2 = test_pair("COM6", "COM7")   # simulator → app.py direction

print("\n" + "=" * 50)
if ok1 and ok2:
    print("BOTH DIRECTIONS WORK — com0com is correctly paired.")
elif ok1 or ok2:
    print("ONE DIRECTION WORKS — com0com pair is one-way (should not happen).")
else:
    print("BOTH FAILED — COM6 and COM7 are NOT paired in com0com.")
    print("Fix: open com0com Setup, delete existing pairs, create a NEW pair")
    print("     assigning one port as COM6 and the other as COM7.")
print("=" * 50)
input("\nPress Enter to exit...")
