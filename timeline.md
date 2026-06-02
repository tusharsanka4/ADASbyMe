Okay to give a basic write up about what this ADAS project is... tbh i have no clue myself im learning the entire thing as i go (Didnt know PID yesterday)

Basic ADAS project. Im gonna use CARLA to simulate the entire process, write code in python to make the car go vroom and not too much vroom and collide into other cars or walls or whatever

so the various parts you need for that are
    -Proportional Integral Differential Controller
    - Stanley Controller
    - MPC (whatever that is)

a few ADAS features generally include
    - Object detection, looking around basically
    - Adaptive Cruise Control, moving around non-chaotically
    - Emergency Braking System, to stop 

a few things you kinda need to have an idea on 
    - Cross Track Error, kinda like how far you are from the given optimal path type thing.
    i


    - Time To Collison, checks and calculates collision possibility and how long it will take to collide if so, used by EBS


Right so coming back after a second, built a basic simulator app to actually try out the things, so far it just runs the PID and Stanley, going to add MPC, and also it runs on python 3.11 for some reason??? No clue on why particularly, but its a simpley pygame app. Nothing Particularly fancy. I don't know if i will go into detail about it right now? I might when i get away from college. Till then i actually have to sit down and read everything that was written.


