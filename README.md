# Autonomous Autopilot for UAVs made in Create : Aeronautics
This code implements a flight controller featuring an autopilot using work done by Lester Dubins for Dubin's vehicles (can only move forward and turn) and SAIL's stanley controller for the create aeronautics mod.
Also features PID stabilization.
Every robotic airship, just like most real life robotic systems, are all different. This code is very much not a "works out of the box" solution and will need to be tailored / tuned to your specific airship.


Docs / How to use

This doc explains how to use the program in context of my airship to hopefully give a better understanding of what needs to be changed for each individual implementation
<details>
  <summary>Important values to adjust (please read)</summary>

  ## gps.lua
  First, coordinate frames (convertMCCoords function in gps.lua). You will need to find and set these values exactly once per airship assembly
  - if you are using the navigation table from create aeronautics, it maps angles which increase clockwise with rotation, thus the code flips this so that angles can be used in a 2d coordinate plane
  - I use CC sable in gps.lua. If you would like to make a CC gps array you will need to change that line of code to instead fetch using the gps api
  - You will notice a -90 in the code. This is is because my airship was assembled facing not directly north. You will need to find this value after assembling your airship. The gui printout for position is helpful here and should read out ~0 degrees when facing approximately east

  ## config.lua
  These are mostly values which you will tune, but some need to be configured on assembly as well as modems in computer craft desync and get new names after every assembly
  For direction names, I started naming them with cardinal directions instead of ship names and then realized later my mistake so for this and haven't gotten around to changing it.
  For peripherals
   - north is bow, south is stern, east is starboard, west is port
  
  The first table in config.lua (D_STR) is the string names of devices the computer is connected to and other initializer values for objects in the following D table
  - If you are using CC's gps you might find it helpful to adjust the alpha setting for smoothing of gps readouts
  The second table wraps these strings and includes other numerical config information
  Most of the names in the config D table for peripherals should be pretty self explanatory. However below are some that I think need more explanation
  - BALLOON subtable
  -- My airship has its balloon divided into 4 compartments, each with 2 steam vents with a redstone relay in between. This is the primary method of stabilization and lift, if your airship does not use the same (or similar enough) setup as mine, you will likely need to change parts of flight controller (documented later)
  - STABILIZERS subtable
  -- My airship has two back stabilizers because I put the engines too low. These are setup in the following way: a rotation controller feeds into a torsion spring both connected with modems.
    -- The torsion spring in Aeronautics can accurately read the angle a shaft is at but cannot rotate it accurately (the setLimitFunction seemingly randomly flips the direction of travel)
    -- The rotation controller is thus needed to accurately set an angle

  The second part (CONFIGS subtable)
  - The autopilot has specific configs for the autopilot (referenced later)
  - The stabilization subtable has the PID (referenced as kp, ki, kd) values for the PID controller which keeps the airship stable.
</details>
<details>
  <summary>Main Loop (how to use cli)</summary>
  
  This file contains the running script for the whole program. It runs three threads. One for the gui, one for the cli, and one for the actual updates
  Here is the usage of the cli with examples. All angle values in the cli are in degrees
  To set altitude (in blocks) use alt num
  ```bash
  alt 240
  ```
  Set roll (rotation about the vehicles main axis running from bow to stern)
  ```
  roll 10
  ```
  Set pitch (rotation about the vehicldes perpendicular to main axis running from port to starboard)
  ```
  pitch 15
  ```
  The CLI help prinout is slightly wrong for autopilot (forgot to update it). The correct way to run the autopilot is to set its destination with autoset x,z,yaw 
  ```
  autoset 134 34 24
  ```
  0 degrees yaw is directly east. I've been wanting to change 0 degrees to point north, but haven't gotten around to it. Change is pretty simple
  To enable/disable the autopilot (and start/stop flying) just type autoset
  ```
  autoset
  ```
</details>
<details>
  <summary>Thruster Class</summary>

  I got annoyed at having to remember what the individual update functions were for each of the peripherals that control thrust/buoyancy for the airship, so I made a general update class called MonoThruster group.
  This class should be able to fit most general implementations of a thruster/lift group in the game (look at the end)
  ```
  MonothrusterGroup:new(setterFuncsList, deviceMax, enableFloor)
  ```
  This class takes in a table of callbacks in setterfuncs list. Each callback represents a different peripheral being invoked. 
  - This is especially useful for my balloon setup redstone relay setup which allows me to control the two steam vents with a signal range 0-31 (using the rrel instead of 0-15 allowing
  Device Max is the internal representations maximum. For example, for redstone relays this number is 16 (analog signal range) For a rotation speed controller this number is 256
  EnableFloor is needed for when inputs need to be an integer (redstone). Rotation speed controllers allow for fractional inputs, so it is turned off for them

  ```
  MonothrusterGroup:set(percent_value)
  ```
  This method sets the effort of the thruster group as a percent value. For example, in my balloon setup 50% triggers one side of the relay to fully power while keeping the other at 0%. 62.5% powers one side fully and also adds an analog signal of 2 to the other side.
  
  If you are making an airship that wants to stabilize itself and the difference the radius in individual thrusters is not 0 or negligible (think an airship with 10 circular ballons all lined up in a frame), basic physics (r * F) tells us that the outside balloons will be much 
  more effective at controllong angular position for that aircraft. If this is your case, probably best to make your own implementation
</details>
<details>
  <summary>Flight Controller (read about settings up thrusters first)</summary>

  The flight controller is the main updater for the flight control loop (shocking)

  ```
  FlightController.new()
  ```
  Generates a flight controller from a config imported via require. 
  This constructor initializes the pid controllers (they're pretty textbook under the hood so I'm not going to go over the class in detail). All you need to know is that the initializer method expects a table with kp,ki,kd
  Sets the default control targets (for my airship it triest to stay stable at an altitude of 200)
  Sets up the thruster groups 

  You may notice the generateThrusterGroupFunction for the balloon lift "thrusters". This is because I need to generate two different lambda's for the redstone relay as it has steamvents directly to the right/left of it. That's right its a factory. I blame my recent experiences with java.
  - If I was using only one redstone relay, the setup would be like the others

  Other thruster setup functions should be relatively straight forward / understandable. Refer to the stabilizers subtable explanation in the configs section for why I retrieve a torsion springs angle but set a gearshift

  ```
  FlightController:update(dt)
  ```
  Takes in the elapsed time in seconds and retrieves corrections from / updates the PID and Autopilot.
  As a reminder, all thrust values are in % from 0 to 1
  Returns a table with a bunch of information thats useful for the gui. 

  ```
  FlightController:setDestination(x,z,yaw)
  ```
  Takes in the desired position from the CLI. The transformToCom function is there and is kind of misnomered with me using CC:Sables get position. Its intended purpose is to set the center of where the airship seeks to. Could be very useful if you want to specifically align a cargo bay on your ship at a specific coordinate

  Rest of the methods are one liners / explainable. Theres a event listener included for the autopilot toggling mostly for the gui.
</details>
<details>
  <summary>The autopilot (make sure you understand how everything else works </summary>

  For this if you want to fully understand the autopilot you'll need to read the linked materials because its a lot. This explanation is more top level and should hopefully serve to guide you through what is implemented rather than the theory behind everything
  There are a lot of functions/values in this file that are old/deprecated as at some point the autopilot had its update method take in no arguments and would try to do everything. I ended up splitting up the functionality so that I could run the actual autopilot update function in the visualizer and test it.

  The autopilot can be split more or less into 3 sections
  1. The path segment type definitions
  2. The theoretical path computation using Dubins methods
  3. The stanley controller for in flight control

  <details>
  <summary>Section 1.</summary>
    
  There are a total of 5 path segment classes, but you will only ever see 3 of them when running the autopilot. These are the circle, line and infinite line.
  Every pathsegment has the following methods
  - Constructor which initializes that segment with necessary information to define it (look at the code)
  - getLength method which returns the length from where the path starts on the segment to where it ends (infinite line is math.huge)
  - getWaypoint method which takes in a length traveled already on that segment and returns a vector representing a waypoint of the position in x/z minecraft space
  - getWaypoints method which takes in a starting length to omit, and a segment length and will generate a list of waypoints (x/z positions) along that curve up to but not including where the path stops being on that segment.
    -- returns a table with the list of waypoints and a "leftover" how much pathlength remains after making all the segment length increments (so like if your path was 7 and segment length was 3, you'd end up with a leftover of 2)
  - getTangent method which takes in a length traveled along that curve and returns a normal vector pointing tangent to that spot on the curve
  - project method which takes in a point in 2d space and finds the point closest on (projects onto) the curve. Returns a table with the distance to the projected point on the curve, the point (waypoint), and length along the curve to reach that point

  The other two path segment types are the abstract PathSegment definition and Impossible segment to represent inside the actual dubin path generator when one of the six paths simply cannot exist
  </details>
  <details>
  <summary>Section2.</summary>
    
  ```
  getDubinPath(X0, theta0, X1, theta1)
  ```
  X0/theta0 starting positon; X1/theta1 ending position.
  Generates a dubins path using the aformentioned segments. I have it also add a little straight line segment near the end in the futile hope that it will make my angle seeking towards ends of paths better (because it is sometimes really bad at getting the angle right)
  Code implementation follows the desmos equations at https://www.desmos.com/calculator/vbocmzun5r
  For more info look online
  I add an "infinite line segment" at the end so that the path does not end and the "front axle" of the vehicle always tracks to stay on the line of correct approach
  Returns a table with the past path (list table composed of path segment classes), length of the best path, string name of the path, start position, and end position
  You may notice that rights and lefts are flipped. This is because we originally transformed y to be negative. You might be able to do without the transformation, this part of robotics of figuring out transformation between coordinate systems without an equation is genuinely where I suck at the most

  There are some helper functions which mirror some of the methods of the path segments. These do pretty much the same thing but return over the entire path instead of a particular segment.
  - One small note is that the project method has a window which it searches for a projection. This is to avoid the infinite segment (which comes last) from winning over when it should not be (for example if youre almost on the positive east X axis and you set your end yaw destination to 0, the airship control would naturally lock on to the infinite path segment)
  </details>

  <details>
   <summary>Section 3.</summary>
    
  ```
  Autopilot:new(config)
  ```
  Initializes a autopilot class with a given config
  needed configs for my autopilot
  - kp/kd, update function basically has a PD controller for achieving the desired heading. I lowkey don't use the derivative though as I've found it does very little
  - stanley_k - how aggressive the stanley controller is in turning towards the line. If you set this too low, your airship will only follow the direction of the line and end up at the wrong coordinates. If you set this too high, you risk being to aggressive and making turns that are way too sharp which could lead to spinning almost in place
  - front-axle-offset - stanley controller finds the distance between the front axle of the "car" and the path. If you set this too low you'll react too late. Higher values are usually recommended but don't go above turn radius
  - end_error - acceptable distance error for autopilot auto shutoff when it has reached its destination
  - kp_dist - decrease in speed proportional to distance left on the path
  - turn_radius - big one, represents the minimum turn radius that the paths will be planned around. In reality I heavily recommend making this slightly larger than the actual turn radius (like multiply by 1.3) because with a perfect turn radius you need perfect tuning on the stanley_k value
  - COM {} - lowkey in the incorrect spot but leftover from when the autopilot used to do this math. Look at flight controller section for more info

  theres also some leftover values from when I had this thing running pure pursuit along waypoints (generateWaypoints and generateWaypoint are artifacts of this, but I've left more detailed docs for those in hopes that someone can make a good map of what path the ship is following)

  ```
  Autopilot:update(dt, pos, vel)
  ```
  Takes in an elapsed time, position (2DVector, heading), and the forward speed of the vehicle. I called it vel cause I was planning on passing in a vector of the vehicles full 2d speed vector in the future, but for now its just a scalar
  The update function runs the stanley controller to get a desired heading, finds the error between the current heading and desired heading, and then adjusts motor efforts (0 to 1) to adjust for this. I use a system where I only decrease motor speeds to try to make the airship as fast as possible at the expense of turn radius
  - when the airship gets slower closer to the end, there is some positive increase leeway allowed for greater angular percision
  returns the motor efforts. If you have a rudder based system, it may be more useful to modify the code to return a scaled error or something
  - length of the stored dubin path for some reason. Dont remember why I did this I think it should've been a distance left on path marker ( so what remaining is)
  - the current position, also don't remember why likely previously used for the GUI
  - current_prog which is the distance along the path that the current position of the ship projects to
  - remaining - remaining length on the path

  ```
  stanleyControl(path, pos, front_axle, proj, k, v)
  ```
  I stuck pretty close to the version described in the paper. The only inputs that might not be obvious is pos which is a the list of a 2d vector and a heading, and proj which is the projected location of the front axle on the path

  The other functions (such as the print) aren't really relevant (and I'm pretty sure the print doesn't even work anymore)
  </details>
</details>
<details>
  <summary>Visualization (GUI/testsuite/python script</summary>

  The gui is implemented with basalt. It's pretty straight forward, you are more likely to be confused by the Basalt docs honestly

  The testsuite/python script file I think I generated mostly with claude because lazy and also I'm not a physics major who knows how to properly model a blimp
  - you need python and the associated package matplotlib to visualize a potential path. If you try to implement my autopilot and its behaving weird for seemingly no reason, I'd heavily recommend playing around with this, it is likely that some values are set just too aggressively

</details>


I think this should be a decent overview if you read it carefully (and also have the code pulled up at the same time). Might go back and annotate some of the functions with these comments to make it a little more clear what everything does without needing to look at this readme
