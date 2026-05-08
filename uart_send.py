import serial
import time
import sys

# Configure the serial port (Using UART2 for your Pi 5)
try:
    stm32 = serial.Serial(
        port='/dev/ttyAMA2',  
        baudrate=115200,      
        timeout=1
    )
    print("Serial port opened successfully!")
except Exception as e:
    print(f"Error opening serial port: {e}")
    sys.exit()

def send_coordinates_char_by_char(x, y, z):
    """Breaks the string down and sends it exactly one character at a time."""
    command_string = f"{x:.1f}#{y:.1f}#{z:.1f}\n"
    print(f"Starting Drip-Feed for: {command_string.strip()}")
    print("Transmitting: ", end='', flush=True)
    
    # Loop through every single character in the string
    for char in command_string:
        
        # Send exactly one byte to the STM32
        stm32.write(char.encode('utf-8'))
        
        # Print it to the Pi's screen so you can watch it send
        print(char, end='', flush=True)
        
        # INCREASED DELAY: Pause for 500 milliseconds (half a second)
        # This is incredibly slow and guarantees no buffer overruns.
        time.sleep(0.5) 
        
    print("\nTransmission complete!")

if __name__ == '__main__':
    # Give the serial connection a second to wake up
    time.sleep(2) 

    try:
        # --- CHANGE THESE NUMBERS TO YOUR TARGET ---
        send_coordinates_char_by_char(450.0, 350.0, 50.0)
        
        time.sleep(2)

    finally:
        stm32.close()
        print("Serial port closed.")