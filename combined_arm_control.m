classdef combined_arm_control
    properties
        kinematics   % armkinematics class
        interface    % arm_interface class
        MinPositionJoint
        MaxPositionJoint
    end

    methods
        function obj = combined_arm_control(sim_obj, robot_name, hand_name, DH_params, MinPositionJoint, MaxPositionJoint)
            % Initialize the arm_interface and armkinematics instances and
            % max and min value of the joint angles of the desired robot
            obj.interface = arm_interface(sim_obj, robot_name, hand_name);
            obj.kinematics = armkinematics(DH_params,MinPositionJoint,MaxPositionJoint);
            obj.MinPositionJoint = MinPositionJoint;
            obj.MaxPositionJoint = MaxPositionJoint;
        end
        
        function move_to_joint_positions(obj, joint_positions)
            % Ensure joint_positions is a column vector
            joint_positions = joint_positions(:);
            
            % Truncate or pad joint_positions to match number of joints
            joint_positions = joint_positions(1:min(length(joint_positions), 7));
        
            % Move the arm to the given joint positions
            obj.interface.set_joints(joint_positions);
        end

        function move_to_position(obj, xyz_start, xyz_end, steps)
            % Move the arm to the desired position in XYZ space
            trajectory = obj.kinematics.move_to_position(xyz_start, xyz_end, steps);
            
            % Move the arm along the trajectory
            for i = 1:steps
                % Move the arm to the current joint positions
                obj.move_to_joint_positions(trajectory(:, i));
                
                % Small pause to allow the simulation to update
                pause(0.1);
            end
        end
        
        %%%%%% NOT WORKING %%%%%%%%%
        function desired_xyz = get_realCoordinates(obj,base_xyz, xyz_coppelia)
        
            desired_xyz(1) = xyz_coppelia(1) - base_xyz(1);
            desired_xyz(2) = xyz_coppelia(2) - base_xyz(2);
            desired_xyz(3) = xyz_coppelia(3) - base_xyz(3);

            disp('Desired XYZ values');
            disp(desired_xyz);
         
        end
    end
end
