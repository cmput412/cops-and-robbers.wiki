# 1. Purpose
_Cops and Robbers_ is a dual functioning node where the turtlebot can either be a Cop or a Robber. The cops goal is to track and follow a robber at a safe distance using LaserScan data in real time. While the robbers goal is to maneuver the world safely while evading its pursuing cop.


# 2. Pre-requisites
Required: Kobuki Turtlebot, Logitech wireless controller, RGB-D sensor 

First, make sure you have ROS kinetic installed on your machine, follow the [tutorial](http://wiki.ros.org/kinetic/Installation) on ROS wiki.

After ROS is installed clone the GitHub repository onto the root of your computer.

`cd ~`

`git clone  https://github.com/cmput412/cops-and-robbers.git`

Once cloned all of the files required to run the node are on your device. 



# 3. Execute
Start by opening a new terminal to source our installed version of ROS and the repository's workspace

`source /opt/ros/kinetic/setup.bash`

`cd ~/cops-and-robbers/catkin_ws`

`source devel/setup.bash`

Now we must open three terminal windows to launch the required ROS files to successfully run Turtlebot.\
First we need a running roscore that our nodes can communicate over

`roscore`

Secondly we need to have a running turtlebot instance

`roslaunch turtlebot_bringup minimal.launch`

After that we must start up our RGB-D sensor

`roslaunch turtlebot_bringup 3dsensor.launch`

Now that everything is running, in a new window proceed to the directory containing the cops and robbers node

`cd ~/cops-and-robbers/catkin_ws/src/cops_robbers/src/`

Run the node

`./cop_and_robber.py`

The program starts in a sleeping state, use the 'Y' button on the logitech controller to change modes, a Red LED represents the mode robber, while a green LED represents cop. After you have selected a mode press 'A' on the logitech controller to begin the process. When you wish to quit pressing "B" will return the turtlebot to a sleeping state.

# 4. Concepts and Code
## 4.a. Cop Concept
### Main Algorithm
The main concept behind the follower state of the program is that it uses the laser scan to "see" the world around it, and takes action based on the scan. By differentiating between objects and their respective sizes, we are able to determine which objects within the scan are in fact another robot to be followed (if the calculated size is ~30 cm) or an obstacle otherwise.  

The core execution code is below:

```python
while not rospy.is_shutdown():
            if self.stop:
                self.stop = 0
                return 'Sleep'
            # Check movement thresholds
            if self.minimum_range != None:
                if ( self.follow_distance - self.follow_distance_err ) > self.minimum_range: #Too close to followed object
      
                    # Compute the linear component of the movement
                    self.twist.linear.x = (self.minimum_range - self.follow_distance) * self.lin_x_scale #negative speed as the desired minimum following range is less than the current distance

                elif ( self.follow_distance + self.follow_distance_err ) < self.minimum_range: # too close
                    self.twist.linear.x = (self.minimum_range - self.follow_distance) * self.lin_x_scale #positive

                self.twist.angular.z =  self.followed_angle * self.angular_scale #compute angular speed, simply the angle of the tracked robot away from center in radians times some scarlar
             
            #Publish the movement command
            self.vel_pub.publish(self.twist)
```

The code about is mostly self explanatory, if the follower robot is too close to the tracked robot, corrective action is taken by increasing or decreasing the linear speed. Note how (self.minimum_range - self.follow_distance) will automatically scale the speed to higher magnitude values when there is a large difference between the two values. Next we detail how self.minimum_range and self.followed_angle are determined.

### Scan Callback

The main code for the scan call back:
```python
def laser_callback(self,msg):
    angle_min = msg.angle_min #minimum 
    angle_max = msg.angle_max
    angle_increment = msg.angle_increment

    self.process_scan(msg.ranges, angle_min, angle_max, angle_increment)
```





