cd /home/jetson/Desktop/shaobing/26Navigation
sudo chmod 666 /dev/ttyACM*
source install/setup.bash
nohup ros2 launch rm_serial_driver rm_serial_driver.launch.py > serial_bringup.log 2>&1 &