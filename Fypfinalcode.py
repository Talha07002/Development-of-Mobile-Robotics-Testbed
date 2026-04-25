import cv2
import numpy as np
import time
import serial

# Initialize serial communication with NodeMCU
ser = serial.Serial('COM12', 9600)
time.sleep(1)  # Wait for connection to establish

# Constants
DISTANCE_THRESHOLD = 50  # Distance threshold in pixels to determine if opponent is near the ball

def send_command_with_speed(robot_id, command, speed):
    full_command = f"{robot_id}{command}{speed}\n"
    try:
        ser.write(full_command.encode())
        print(f"Sent Command: {full_command} with speed: {speed}")
    except Exception as e:
        print(f"Error sending command: {e}")


def calculate_distance(point1, point2):
    return np.linalg.norm(np.array(point1) - np.array(point2))


def find_robot_orientation(contour):
    epsilon = 0.02 * cv2.arcLength(contour, True)
    approx = cv2.approxPolyDP(contour, epsilon, True)
    if len(approx) == 3:
        pts = approx.reshape(3, 2)
        sides = [
            (np.linalg.norm(pts[0]-pts[1]), 0, 1),
            (np.linalg.norm(pts[1]-pts[2]), 1, 2),
            (np.linalg.norm(pts[2]-pts[0]), 2, 0)
        ]
        shortest_side = min(sides, key=lambda x: x[0])
        base_points = pts[np.array([shortest_side[1], shortest_side[2]])]
        apex_point = pts[shortest_side[2]]
        base_midpoint = np.mean(base_points, axis=0)
        orientation_vector = apex_point - base_midpoint
        return orientation_vector, apex_point.astype(int), base_midpoint.astype(int)
    return None, None, None

def calculate_orientation_command(robot_position, orientation_vector, target_position):
    target_vector = np.array(target_position) - np.array(robot_position)
    orientation_norm = orientation_vector / np.linalg.norm(orientation_vector)
    target_norm = target_vector / np.linalg.norm(target_vector)
    angle = np.arccos(np.clip(np.dot(orientation_norm, target_norm), -1.0, 1.0))
    cross_product = np.cross(np.append(orientation_norm, 0), np.append(target_norm, 0))[2]
    forward_threshold = 0.1  # Adjust this threshold based on your setup
    if abs(angle) <= forward_threshold:
        return '1'  # Forward command     
    else:
        if cross_product > 0:
            return '3'  # Rotate left
        else:
            return '4'  # Rotate right

def robot_reached_ball(robot_position, ball_position, tolerance=70):
    return calculate_distance(robot_position, ball_position) < tolerance

def is_ball_aligned(robot_position, ball_position):
    alignment_threshold = 10  # Adjust this threshold based on your setup
    return abs(robot_position[0] - ball_position[0]) < alignment_threshold

def avoid_obstacles(robot_position, robot_orientation, goal_position, opponent_positions, avoidance_radius=100):
    for opponent_position in opponent_positions:
        if calculate_distance(robot_position, opponent_position) < avoidance_radius:
            # Calculate vector to avoid the opponent
            avoid_vector = np.array(robot_position) - np.array(opponent_position)
            avoid_vector = avoid_vector / np.linalg.norm(avoid_vector) * avoidance_radius
            goal_position = np.array(robot_position) + avoid_vector
            break
    return calculate_orientation_command(robot_position, robot_orientation, goal_position)

def robot_reached_goal(robot_position, goal_position, tolerance=70):
    return calculate_distance(robot_position, goal_position) < tolerance

def calculate_velocity(distance, max_speed=50, min_speed=30, threshold=200):
    if distance > threshold:
        return max_speed
    elif distance < min_speed:
        return min_speed
    else:
        return int((distance / threshold) * (max_speed - min_speed) + min_speed)


# Main loop for processing video frames
cap = cv2.VideoCapture(1)
last_red_robot_command = None
last_blue_robot_command = None
goal_mode = False  # Initialize the goal mode flag

while True:
    ret, frame = cap.read()
    if not ret:
        break

    frame_height, frame_width = frame.shape[:2]
    goal_width, goal_height = frame_width // 10, frame_height // 3
    
    GOAL_POINT_A = (goal_width // 2, frame_height // 2)
    GOAL_POINT_B = (frame_width - goal_width // 2, frame_height // 2)
    cv2.rectangle(frame, (0, frame_height // 2 - goal_height // 2), (goal_width, frame_height // 2 + goal_height // 2), (255, 255, 255), 2)
    cv2.putText(frame, 'A', (goal_width // 2, frame_height // 2), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
    cv2.rectangle(frame, (frame_width - goal_width, frame_height // 2 - goal_height // 2), (frame_width, frame_height // 2 + goal_height // 2), (255, 255, 255), 2)
    cv2.putText(frame, 'B', (frame_width - goal_width + goal_width // 2, frame_height // 2), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)

    hsv_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower_green = np.array([40, 40, 40])
    upper_green = np.array([70, 255, 255])
    lower_red1 = np.array([0, 100, 100])
    upper_red1 = np.array([10, 255, 255])
    lower_red2 = np.array([160, 100, 100])
    upper_red2 = np.array([180, 255, 255])
    red_mask1 = cv2.inRange(hsv_frame, lower_red1, upper_red1)
    red_mask2 = cv2.inRange(hsv_frame, lower_red2, upper_red2)
    lower_blue1 = np.array([90, 100, 100])
    upper_blue1 = np.array([140, 255, 255])
    lower_blue2 = np.array([90, 100, 100])
    upper_blue2 = np.array([160, 255, 255])
    blue_mask1 = cv2.inRange(hsv_frame, lower_blue1, upper_blue1)
    blue_mask2 = cv2.inRange(hsv_frame, lower_blue2, upper_blue2)
    lower_yellow = np.array([20, 100, 100])
    upper_yellow = np.array([30, 255, 255])
    yellow_mask = cv2.inRange(hsv_frame, lower_yellow, upper_yellow)
    lower_purple = np.array([130, 100, 100])
    upper_purple = np.array([160, 255, 255])
    purple_mask = cv2.inRange(hsv_frame, lower_purple, upper_purple)
    
    red_mask = cv2.bitwise_or(red_mask1, red_mask2)
    green_mask = cv2.inRange(hsv_frame, lower_green, upper_green)
    blue_mask = cv2.bitwise_or(blue_mask1, blue_mask2)
    opponent_mask = cv2.bitwise_or(purple_mask, yellow_mask)

    green_contours, _ = cv2.findContours(green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    red_contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blue_contours, _ = cv2.findContours(blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    purple_contours, _ = cv2.findContours(purple_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    yellow_contours, _ = cv2.findContours(yellow_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                                          
    green_ball_position = None
    red_robot_position = None
    blue_robot_position = None
    red_robot_orientation = None
    blue_robot_orientation = None
    opponent_positions = []

    # Detect the green ball position and draw a fixed-radius circle
    for contour in sorted(green_contours, key=cv2.contourArea, reverse=True)[:1]:
        M = cv2.moments(contour)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            green_ball_position = (cx, cy)
            scaling_factor_to_pixels = 100  # This is an example value; you need to determine the correct value for your setup
            radius_pixels = int((1 * scaling_factor_to_pixels) / 2)  # Convert 1-inch diameter to radius in pixels
            cv2.circle(frame, (cx, cy), radius_pixels, (0, 255, 0), 2)
            cv2.putText(frame, 'Ball', (cx - radius_pixels, cy - radius_pixels - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)

    # Detect and process contours for the red robot
    for contour in red_contours:
        orientation_vector, apex, base_midpoint = find_robot_orientation(contour)
        if orientation_vector is not None and apex is not None:
            red_robot_position = apex
            red_robot_orientation = orientation_vector
            cv2.drawContours(frame, [contour], -1, (0, 0, 255), 2)
            cv2.circle(frame, tuple(apex), 5, (255, 0, 0), -1)  # Marking the head/front
            cv2.line(frame, tuple(apex), tuple(base_midpoint), (255, 0, 0), 2)
            break  # Assuming only one red robot

    # Detect and process contours for the blue robot
    for contour in blue_contours:
        orientation_vector, apex, base_midpoint = find_robot_orientation(contour)
        if orientation_vector is not None and apex is not None:
            blue_robot_position = apex
            blue_robot_orientation = orientation_vector
            cv2.drawContours(frame, [contour], -1, (255, 0, 0), 2)
            cv2.circle(frame, tuple(apex), 5, (0, 0, 255), -1)  # Marking the head/front
            cv2.line(frame, tuple(apex), tuple(base_midpoint), (0, 255, 255), 2)
            break  # Assuming only one blue robot
# Detect and process contours for the purple opponent robots
    for contour in purple_contours:
        orientation_vector, apex, base_midpoint = find_robot_orientation(contour)
        if orientation_vector is not None and apex is not None:
           opponent_positions.append(apex)  # Add opponent position to the list
           opponent_orientation = orientation_vector
           cv2.drawContours(frame, [contour], -1, (130, 0, 130), 2)  # Purple for opponent robots
           cv2.circle(frame, tuple(apex), 5, (130, 0, 130), -1)  # Marking the head/front
           cv2.line(frame, tuple(apex), tuple(base_midpoint), (130, 0, 130), 2)
           break

# Process yellow opponent robots
    for contour in yellow_contours:
        orientation_vector, apex, base_midpoint = find_robot_orientation(contour)
        if orientation_vector is not None and apex is not None:
            opponent_positions.append(apex)  # Overwrite with the single position
            opponent_orientation = orientation_vector
            cv2.drawContours(frame, [contour], -1, (0, 255, 255), 2)  # Yellow for yellow robots
            cv2.circle(frame, tuple(apex), 5, (0, 255, 255), -1)  # Marking the head/front
            cv2.line(frame, tuple(apex), tuple(base_midpoint), (0, 255, 255), 2)
            break



    if green_ball_position:
        if red_robot_position is not None:
            red_distance = calculate_distance(red_robot_position, green_ball_position)
            print(f"Distance from Red Robot to Ball: {red_distance}")
        else:
            red_distance = float('inf')

        if blue_robot_position is not None:
            blue_distance = calculate_distance(blue_robot_position, green_ball_position)
            print(f"Distance from Blue Robot to Ball: {blue_distance}")
        else:
            blue_distance = float('inf')

        if len(opponent_positions) > 0:
            opponent_distances = [calculate_distance(pos, green_ball_position) for pos in opponent_positions]
            closest_opponent_distance = min(opponent_distances)
            print(f"Closest Opponent Distance to Ball: {closest_opponent_distance}")
        else:
            closest_opponent_distance = float('inf')

        OFFSET = 0.1
        if abs(red_distance - blue_distance) < OFFSET:
            red_distance -= OFFSET

        closest_robot = 'A' if red_distance < blue_distance else 'B'

        if closest_opponent_distance < DISTANCE_THRESHOLD:
            if last_red_robot_command:
                send_command_with_speed('A', '0', 0)  # Stop red robot
                last_red_robot_command = None
            if last_blue_robot_command:
                send_command_with_speed('B', '0', 0)  # Stop blue robot
                last_blue_robot_command = None
        else:
            if closest_robot == 'A' and red_robot_position is not None:
                speed = calculate_velocity(red_distance)
                if goal_mode:
                    target_position = GOAL_POINT_A
                    goal_distance = calculate_distance(red_robot_position, GOAL_POINT_A)
                    print(f"Distance from Red Robot to Goal Point A: {goal_distance}")
                    command = avoid_obstacles(red_robot_position, red_robot_orientation, target_position, opponent_positions)
                    print(f"Red robot moving towards goal point A with command: {command}")

                    
                    if robot_reached_goal(red_robot_position, GOAL_POINT_A, tolerance=70):
                       print("Red robot has reached goal point A")
                       send_command_with_speed('A', '0')  # Stop red robot
                       print("Red robot has stopped")
                else:
                    target_position = green_ball_position
                    command = calculate_orientation_command(red_robot_position, red_robot_orientation, target_position)
                
                if command != last_red_robot_command:
                    send_command_with_speed('A', command, speed)
                    last_red_robot_command = command
                
                if last_blue_robot_command:
                    send_command_with_speed('B', '0', 0)
                    last_blue_robot_command = None
            
            elif closest_robot == 'B' and blue_robot_position is not None:
                speed = calculate_velocity(blue_distance)
                if goal_mode:
                    target_position = GOAL_POINT_B
                    goal_distance = calculate_distance(blue_robot_position, GOAL_POINT_B)
                    print(f"Distance from Blue Robot to Goal Point B: {goal_distance}")
                    command = avoid_obstacles(blue_robot_position, blue_robot_orientation, target_position, opponent_positions)
                    print(f"Blue robot moving towards goal point B with command: {command}")

                    if robot_reached_goal(blue_robot_position, GOAL_POINT_A, tolerance=70):
                       print("blue robot has reached goal point A")
                       send_command_with_speed('B', '0')  # Stop red robot
                       print("blue robot has stopped")
                else:
                    target_position = green_ball_position
                    command = calculate_orientation_command(blue_robot_position, blue_robot_orientation, target_position)
                
                if command != last_blue_robot_command:
                    send_command_with_speed('B', command, speed)
                    last_blue_robot_command = command
                
                if last_red_robot_command:
                    send_command_with_speed('A', '0', 0)
                    last_red_robot_command = None

    # Display the frame
    cv2.imshow("Frame", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
ser.close()