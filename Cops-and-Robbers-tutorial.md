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

        self.twist.angular.z =  self.followed_angle * self.angular_scale #compute angular speed, simply the angle of the tracked robot away from center in radians times some scalar
             
            #Publish the movement command
            self.vel_pub.publish(self.twist)
```

The code about is mostly self explanatory, if the follower robot is too close to the tracked robot, corrective action is taken by increasing or decreasing the linear speed. Note how (self.minimum_range - self.follow_distance) will automatically scale the speed to higher magnitude values when there is a large difference between the two values. Next we detail how self.minimum_range and self.followed_angle are determined.

### Scan Callback

The main code for the scan call back:
```python
def laser_callback(self,msg):
    angle_min = msg.angle_min #minimum angle of scan 
    angle_max = msg.angle_max #maximum angle of scan
    angle_increment = msg.angle_increment #angular difference between two adjacent points in the scan

    self.process_scan(msg.ranges, angle_min, angle_max, angle_increment)
```

The first block of code is self-explanatory. Most of the relevant computation takes place in the process_scan method. 
```python
def process_scan(self, scan, angle_min, angle_max, angle_increment):
    """Sets angle of tracked object, as well as range of followed object"""

    minimum_range = 10000 # arbitray big number
    scan = list(scan)
    counter = 0 #position of minimum point within array

    #find minimum range point
    for i in range(len(scan)):
        if scan[i] < minimum_range and (not math.isnan(scan[i])) :
            minimum_range = scan[i]
            counter = i

    #next check if this is the robot to be followed
    size, objStart_ind, objEnd_ind  =  self.obj_point_range(minimum_range, counter, scan, angle_min, angle_max, angle_increment)
        
    if size < 0.3 and size > 0.1  and (objStart_ind > 40) and (objEnd_ind < 595) : # of object is of correct size
        self.followed_angle = angle_min + (counter * angle_increment) #gives the position of the object in radians
        self.minimum_range = minimum_range
```


Block by block, the code works as follows:

```python
minimum_range = 10000 # arbitray big number
scan = list(scan)
counter = 0 #position of minimum point within array

#find minimum range point
for i in range(len(scan)):
    if scan[i] < minimum_range and (not math.isnan(scan[i])) :
        minimum_range = scan[i]
        counter = i
```

First the point with minimum distance is found (along with it's index)

```python
size, objStart_ind, objEnd_ind  =  self.obj_point_range(minimum_range, counter, scan, angle_min, angle_max, angle_increment)
```

Next, calculate the size of this point, as well as the indices within the scan of its start and end. obj_point_range details will be given further down. 

```python
if size < 0.3 and size > 0.1  and (objStart_ind > 40) and (objEnd_ind < 595) : # of object is of correct size
    self.followed_angle = angle_min + (counter * angle_increment) #gives the position of the object in radians
    self.minimum_range = minimum_range
```

Lastly, if the object is the correct size (that of a robot) and does not overlap with the edges of the scan (which could mean the object is in fact larger) we update self.minimum_range and self.followed_angle. O/W the object is not a robot and continue on current trajectory.

### Object Size Determination
The function obj_point_range is where we determine the actual size of an object (and whether there even is an object) based on it's apparent width and distance from the camera. 
```python
objStart = scan_coord
objStart_dist = minimum_range
last_seen = minimum_range

for i in range(scan_coord, 1, -1):
    if not math.isnan(scan[i]) and not math.isnan(scan[i-1]):
        if abs(last_seen - scan[i - 1]) < self.image_recog_offset:
            objEnd_dist = scan[i - 1]
            objStart = i - 1
            last_seen = scan[i-1]
         else: #start of object found
             break
```

First, start at the minimum point to the camera, then track right looking for a large enough difference in distance between two point (indicating the end of the object). Ignore nans as they are scattered throughout the scan and don't mean anything. 

```python
objEnd = scan_coord
objEnd_dist = minimum_range
last_seen = minimum_range

for i in range(scan_coord, len(scan)-1, 1):
    if not math.isnan(scan[i]) and not math.isnan(scan[i+1]):
        if abs(last_seen - scan[i + 1]) < self.image_recog_offset:
            objEnd_dist = scan[i + 1]
            objEnd = i + 1
            last_seen = scan[i + 1]

        else: # end of object found
            break
```
Now, scan left, looking for the end of the object.

```python
objStart_ind = objStart
objEnd_ind = objEnd

objStart = angle_min + objStart * angle_increment
objEnd = angle_min + objEnd * angle_increment

dist = ( objStart_dist + objEnd_dist) / 2 #avg dist away
size = math.sin( abs(objStart - objEnd) / 2 ) * 2 * dist
return size, objStart_ind, objEnd_ind
```

Lastly, find the angles in radians of the start and end of the object, as well as the average distance of it to calculate the actual size (using some trigonometry).

## 4.b Robber Concept

The main concept of the evader is to maneuver the world without collision in a way that will disrupt a tracking robot. This is implemented through three states, a starting state, a driving state, and a turning state. Throughout all of these states Laser scan data is used to determine the distance too the objects infant of the robot.

### Scan Callback

The Laser scan data is processed and the distance data in front of the robot is returned 

```python
def scan_callback(self, msg):
        self.g_range_ahead =  msg.ranges[len(msg.ranges)/2]

```

### Start State

The robber's initial state is a hardcoded maneuver which is used to throw off the tracking robot's sensors. This is done by slowly approaching the Cop and then making a 90 degree turn and accelerating horizontally through their line of sight.

```python
twist = Twist()
            while state_change_time > rospy.Time.now():
                if self.stop:
                    self.stop = 0
                    return 'Sleep'
                twist.linear.x = -0.1
                self.cmd_vel_pub.publish(twist)
            twist.linear.x = 0
            self.cmd_vel_pub.publish(twist)
            state_change_time = rospy.Time.now() + rospy.Duration(5)
            twist = Twist()
            while state_change_time > rospy.Time.now():
                twist.angular.z = pi/7
                self.cmd_vel_pub.publish(twist)
                if self.stop:
                    self.stop = 0
                    return 'Sleep'

            twist = Twist()
            self.cmd_vel_pub.publish(twist)


            return 'BacktoForwardDriving'
```

### Turning state

The turning state is fairly straightforward, essentially the robot randomly picks to turn left or right, after that the robot turns until it has enough space to comfortably drive forward again.

```python
def execute(self, userdata):
        direction = numpy.random.randint(0,2) # 0 turn left, 1 turn right
        rospy.loginfo('Executing state Turning')
        state_change_time = rospy.Time.now() + rospy.Duration(5)

        while not rospy.is_shutdown():

            if self.stop:
                self.stop = 0
                return 'Sleep'

            twist = Twist()
            if direction == 0:
                twist.angular.z = 2
            else:
                twist.angular.z = -2 
                
            rospy.loginfo(self.g_range_ahead)
            rospy.loginfo(g_obstacle_stopping)
            if (self.g_range_ahead > g_obstacle_stopping ):
                return 'BacktoForwardDriving'

            
            self.cmd_vel_pub.publish(twist)
            self.rate.sleep()

        return 'Done'
```

### Driving state

The robber's driving state is a simple state that drives forward until an object appears within a specified range, once an object comes within range the turning state is triggered. If a mistake is made and the robot bumps into something, it is notified of the collision and reverses slightly before also entering the turning state.

```python
def execute(self, userdata):
        g_obstacle_stopping = 1
        rospy.loginfo('Executing state DrivingForward')
        state_change_time = rospy.Time.now() + rospy.Duration(30)


        while not rospy.is_shutdown():
            if self.stop:
                self.stop = 0
                return 'Sleep'
                
            if self.hit:
                twist = Twist()
                twist.linear.x = -0.2
                self.cmd_vel_pub.publish(twist)
                time.sleep(1)
                twist = Twist(0)
                self.cmd_vel_pub.publiah(twist)
                return 'Obstacle'


            if (self.g_range_ahead < g_obstacle_stopping):
                print(self.g_range_ahead, " ", g_obstacle_stopping)
                return 'Obstacle'

            twist = Twist()
            twist.linear.x = 0.6

            self.cmd_vel_pub.publish(twist)
            self.rate.sleep()

        return 'Done'
```

Click here to access the full code for [Cops and Robbers](https://github.com/cmput412/cops-and-robbers/blob/master/catkin_ws/src/cops_robbers/src/cop_and_robber.py)