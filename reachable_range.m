function reachable_range(robot_arm)
    % Define the joint limits (assuming they are stored in the robot_arm object)
    min_joint_angles = robot_arm.MinJointPos;
    max_joint_angles = robot_arm.MaxJointPos;
    
    % Define the step size for the joint angles
    step_size = pi/18; % 10 degrees
    
    % Initialize arrays to store reachable positions
    reachable_positions = [];
    
    % Iterate over all possible joint configurations within limits
    for theta1 = min_joint_angles(1):step_size:max_joint_angles(1)
        for theta2 = min_joint_angles(2):step_size:max_joint_angles(2)
            for theta3 = min_joint_angles(3):step_size:max_joint_angles(3)
                for theta4 = min_joint_angles(4):step_size:max_joint_angles(4)
                    for theta5 = min_joint_angles(5):step_size:max_joint_angles(5)
                        for theta6 = min_joint_angles(6):step_size:max_joint_angles(6)
                            % Define the joint configuration
                            joint_angles = [theta1, theta2, theta3, theta4, theta5, theta6];
                            
                            % Compute the forward kinematics to get end-effector position
                            end_effector_pos = robot_arm.forward_kinematics(joint_angles);
                            
                            % Store the position
                            reachable_positions = [reachable_positions; end_effector_pos];
                        end
                    end
                end
            end
        end
    end
    
    % Compute the range of reachable positions
    min_reachable = min(reachable_positions);
    max_reachable = max(reachable_positions);
    
    % Print the results
    fprintf("Reachable range of the end-effector:\n");
    fprintf("X: [%f, %f]\n", min_reachable(1), max_reachable(1));
    fprintf("Y: [%f, %f]\n", min_reachable(2), max_reachable(2));
    fprintf("Z: [%f, %f]\n", min_reachable(3), max_reachable(3));
end