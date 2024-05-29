classdef pick_n_place
    properties
    
        arm_ctrl
        interface
        idle_xyz
        pick_rot
        place_rot

        link_size
        max_joint_rot
        min_joint_rot

        offset
    end

    methods
        
        %% Constructor
        function obj = pick_n_place(arm_ctrl, max_rot, min_rot)
        
            obj.arm_ctrl = arm_ctrl;
            %obj.interface = interface;
            
            obj.idle_xyz = [ -0.425 ;  0.000 ; 1.400 ;   90 ;  -90 ; 0 ;   70 ];
            obj.pick_rot = [0; 0; 0; 90];                                       
            obj.place_rot = [0; 0; 0; 0];
            
            obj.max_joint_rot = max_rot;
            obj.min_joint_rot = min_rot;

        end
        
        %% Main Functions

        function [error, theta_sol, ee_pos] = move2pickNplace(obj, arm_base, pickNplace_xyz, ReadArmJoints, pick, place)
            
            if (pick && ~place)                     % -----> Pick <-----
                
                P_A = obj.arm_ctrl.pCopp_to_pArm(arm_base, 0, pickNplace_xyz);
                P_des = [P_A' , obj.pick_rot(1:3)'];
            
                % Inverse Kinematic:
                [error, theta_out] = obj.arm_ctrl.inverse_kinematics(P_des, obj.pick_rot(4,1));
                theta_sol = obj.arm_ctrl.solutionSel(theta_out, ReadArmJoints);
            
                % See if the arm is i the desired position:
                [hand_position, ~, ~, ~, ~] = obj.arm_ctrl.direct_kinematics(ReadArmJoints);
                
                p_C = obj.arm_ctrl.pArm_to_pCopp(arm_base, 0, hand_position);
                
                ee_pos = p_C;
    
                disp('Arm to Coppelia:');
                disp(p_C);

                %%%%% ADD adjustments
                

            elseif (~pick && place)                 % ----> Place <-----
                    
                P_A = obj.arm_ctrl.pCopp_to_pArm(arm_base, 0, pickNplace_xyz);
                P_des = [P_A' , obj.place_rot(1:3)'];
            
                % Inverse Kinematic:
                [error, theta_out] = obj.arm_ctrl.inverse_kinematics(P_des, obj.place_rot(4,1));
                theta_sol = obj.arm_ctrl.solutionSel(theta_out, ReadArmJoints);
            
                % See if the arm is i the desired position:
                [hand_position, ~, ~, ~, ~] = obj.arm_ctrl.direct_kinematics(ReadArmJoints);
                
                p_C = obj.arm_ctrl.pArm_to_pCopp(arm_base, 0, hand_position);
                
                ee_pos = p_C;
    
                disp('Arm to Coppelia:');
                disp(p_C);
                
                %%%%% ADD adjustments
                

            else                                    % no mode is called return to idle
                error = -99;
                fprintf("ERROR: %d, No action decided returning to idle\n", error);
                [~, theta_sol, ~] = idle(arm_base, ReadArmJoints);
            end

        end

        function [error, theta_sol, all_pos, end_pos] = idle(obj, arm_base, ReadArmJoints)
            
            all_pos = zeros(5,3);
            end_pos = obj.idle_xyz(1:3,1);

            P_A = obj.arm_ctrl.pCopp_to_pArm(arm_base, 0, obj.idle_xyz(1:3,1));
            P_des = [P_A' , obj.idle_xyz(4:6)'];
        
            % Inverse Kinematic:
            [error, theta_out] = obj.arm_ctrl.inverse_kinematics(P_des, obj.idle_xyz(7,1));
            theta_sol = obj.arm_ctrl.solutionSel(theta_out, ReadArmJoints);
        
            % See if the arm is i the desired position:
            [hand_position, hand_orientation, wrist_pos, elbow_pos, shoulder_pos] = obj.arm_ctrl.direct_kinematics(ReadArmJoints);
            
            p_C = obj.arm_ctrl.pArm_to_pCopp(arm_base, 0, hand_position);
        
            disp('Arm to Coppelia:');
            disp(p_C);

            all_pos(1,:) = hand_position';
            all_pos(2,:) = wrist_pos';
            all_pos(3,:) = elbow_pos';
            all_pos(4,:) = shoulder_pos';
            all_pos(5,:) = p_C';

            theta_sol = theta_out(:,1);

        end



        %% Secundary Functions
        
        function error = check_position(obj, target_pos, thetas)
            
            [hand_position, ~, ~, ~, ~] = obj.arm_ctrl.direct_kinematics(thetas);

            p_C = obj.arm_ctrl.pArm_to_pCopp(arm_base, 0, hand_position);
            
            if (abs(target_pos - p_C') < 0.01)
                error = 1;
            else
                error = 0;
            end

        end

    end
end