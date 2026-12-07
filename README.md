# Brain-Drone

A DJI Tello drone controlled by the operators brain through a brain-computer interface (BCI) the Mindwave Mobile 2 and an ESP32. The ESP32 connects both the drone and the BCI to receive input from the brain and output it to the drone. The BCI sends bytes of data over Bluetooth which are parsed by the ESP32, giving values for the brains measured attention and mediation, and the quality of the signal. Another input the BCI can detect is blinking. Sending commands to the drone is made easy by the Tello drone SDK, which allows commands to be sent over a Wifi UDP port as strings, such as "takeoff" or "land". The ESP32 fits here perfectly because it has both Bluetooth and Wifi capabilities. Due to the limited possibility of controls from just interpreting brain signals, we decided that an additional input was necessary, so we added an accelerometer to our board for more input options. The board is attached to the operators arm, so that turning and moving the arm will act as an input.

The ESP32 is running multiple tasks on FreeRTOS to handle things such as receiving the BCI data, sending commands to the drone, receiving input from the accelerometer and handling the connection button. The program starts by trying to connect to both the Mindwave Mobile 2 and the Tello. 

# Controls

Hard Blink -> Takeoff / Land

High meditation -> Forward

High attention -> Backward

Arm turned right -> Turn right

Arm turned left -> Turn left

Arm moved up -> Up

Arm moved down -> Down

## Threshholds for the drone controls
Accelerometer rotation and movement: above |0.5|

Attention value: above 60

Meditation value: above 70

# Set up:

SCL -> D22

SDA -> D21

Button -> D4

Ground and 3.3V connection

# Demonstration Videos
A demonstration video and our raw footage can be found [[here]](https://www.youtube.com/playlist?list=PLNqVflx1jKQM)
