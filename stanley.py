import math

class Stanley:
    def __init__(self, k =1.0):
        self.k = k

    #Looping throught all the waypoints in the path from the car's position and finding the closest one.
    def compute(self, car_x, car_y, car_yaw, speed, waypoints):
        min_dist = float('inf')
        closest_idx = 0
        for i, (wx,wy) in enumerate(waypoints):
            dist = math.sqrt((car_x - wx)**2 + (car_y - wy)**2)
            if dist<min_dist:
                min_dist = dist
                closest_idx = i



        #making sure the car doesnt go off rails or out of bounds by finding 
        target_idx = min(closest_idx + 1, len(waypoints) - 1)
        wx,wy = waypoints[target_idx]
        prev_wx, prev_wy = waypoints[closest_idx]
