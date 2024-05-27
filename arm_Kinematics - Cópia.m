classdef arm_Kinematics
    properties
        interface
        link_size
        max_joint_rot
        min_joint_rot
    end
    
    methods
        function obj = arm_Kinematics(arm_interface, links, max_rot, min_rot)
            obj.interface = arm_interface;
            obj.link_size = links;
            obj.max_joint_rot = max_rot;
            obj.min_joint_rot = min_rot;
        end

        function T = Transform_matrix(obj, a, alpha, d, theta)
            T = [
                cosd(theta)                 -sind(theta)                0.0             a;
                sind(theta)*cosd(alpha)      cosd(theta)*cosd(alpha)      -sind(alpha)     -sind(alpha)*d;
                sind(theta)*sind(alpha)      cosd(theta)*sind(alpha)      cosd(alpha)      cosd(alpha)*d;
                0.0                         0.0                         0.0             1.0;
                ];
        end
        
        function hand_rpy = Rotation_matrix(obj, yaw, pitch, roll)
            hand_rpy = [
                    cosd(roll)*cosd(pitch),     -sind(roll)*cosd(yaw)+cosd(roll)*sind(pitch)*sind(yaw),     sind(roll)*sind(yaw)+cosd(roll)*sind(pitch)*cosd(yaw);
                    sind(roll)*cosd(pitch),     cosd(roll)*cosd(yaw)+sind(roll)*sind(pitch)*sind(yaw),      -cosd(roll)*sind(yaw)+sind(roll)*sind(pitch)*cosd(yaw); 
                       -sind(pitch)    ,        cosd(pitch)*sind(yaw)            ,                          cosd(pitch)*cosd(yaw)          
                    ];
        end
        
        function [yaw_x, pitch_y, roll_z] = rotation2RPY(obj, rot)
        
            psi = atan2(-rot(3,1),sqrt(rot(1,1)^2+rot(2,1)^2));
            if abs(psi-pi/2)<0.01 % psi == pi/2 %
                phi = 0;
                the = atan2(rot(1,2),rot(2,2));
            elseif abs(psi+pi/2)<0.01 % psi == -pi/2
                phi = 0;
                the = - atan2(rot(1,2),rot(2,2));
            else
                phi = atan2(rot(2,1)/cos(psi),rot(1,1)/cos(psi));
                the = atan2(rot(3,2)/cos(psi),rot(3,3)/cos(psi));
            end
            yaw_x=the; 
            pitch_y=psi; 
            roll_z = phi;
        
        end

        function [hand_position, hand_orientation, wrist_pos, elbow_pos, shoulder_pos] = direct_kinematics(obj, joints_theta)
        
            %%%%%%%%%%%%%%%%
            %   DH PARAMS
            %%%%%%%%%%%%%%%%
    
            T0_1 = obj.Transform_matrix(0.0, 0.0, obj.link_size(1), joints_theta(1));
            T1_2 = obj.Transform_matrix(0.0,  90, 0,                joints_theta(2));
            T2_3 = obj.Transform_matrix(0.0, -90, obj.link_size(2), joints_theta(3));
            T3_4 = obj.Transform_matrix(0.0,  90, 0,                joints_theta(4));
            T4_5 = obj.Transform_matrix(0.0, -90, obj.link_size(3), joints_theta(5));
            T5_6 = obj.Transform_matrix(0.0, -90, 0,                joints_theta(6));
            T6_7 = obj.Transform_matrix(0.0,  90, obj.link_size(4), joints_theta(7));
    
            %%%%%%%%%%%%%%%%

            Tshoulder = T0_1;
            Telbow = Tshoulder * T1_2 * T2_3;
            Twrist = Telbow * T3_4 * T4_5;
            Thand = Twrist * T5_6 * T6_7;
            
            %---Cartesian coordinates of S, E, W
            
            xS_0=Tshoulder(1,4);
            yS_0=Tshoulder(2,4);
            zS_0=Tshoulder(3,4);
            shoulder_pos = [xS_0, yS_0, zS_0]';

            xE_0=Telbow(1,4);
            yE_0=Telbow(2,4);
            zE_0=Telbow(3,4);
            elbow_pos = [xE_0, yE_0, zE_0]';

            xW_0=Twrist(1,4);
            yW_0=Twrist(2,4);
            zW_0=Twrist(3,4);
            wrist_pos = [xW_0, yW_0, zW_0]';
            
            %---Cartesian coordinates of Hand {7}
            % with respect to base {0}
            xh_0=Thand(1,4);
            yh_0=Thand(2,4);
            zh_0=Thand(3,4);
            Ph_0=[xh_0, yh_0, zh_0]';
            
            %---Orientation of Hand {7} with respect to base {0}: Roll-Pitch-Yaw
            %angles
            R07 = Thand(1:3,1:3);
            [yaw_x, pitch_y, roll_z] = obj.rotation2RPY(R07);
            Hand_orientation_deg=[yaw_x, pitch_y, roll_z]'*180/pi;
            
            %---conclusion of Direct kinematics
            % Hand pose:
            hand_position = Ph_0;
            hand_orientation = Hand_orientation_deg;

        end
        
        
        
        % receives x y z and r p y and alpha
        function [error,joints_theta] = inverse_kinematics(obj, dhand_pos, dhand_rpy, alpha)

            joints_theta = zeros(7,1);
            
            disp('-- DEBUG -- hand XYZ');
            disp(dhand_pos);
            disp('-- DEBUG -- hand RPY');
            disp(dhand_rpy);

            % --- Define desired hand position and angles

            Ph0_des = dhand_pos';
            R07_des = obj.Rotation_matrix(dhand_rpy(1), dhand_rpy(2), dhand_rpy(3));
            

            %---From desired hand position compute desired wrist
            % position with respect to base{0}

            %z_07=T07_des(1:3,3);
            %Pw0_des = Ph0_des - obj.link_size(4) * z_07;

            W = Ph0_des -obj.link_size(4)  *R07_des(1:3,3);
            %W = Pw0_des;
            
            % Position of the Shoulder:
            S = [0; 0; obj.link_size(1)];

            %------Compute theta_4 Elbow angle -----
            Lsw = norm( W - S);
            
            L_2 = obj.link_size(2);
            L_3 = obj.link_size(3);

            arg4= (-L_2^2 - L_3^2 + Lsw ^2)/(2 * L_2 * L_3);

            if (arg4 > 1) || (arg4 < -1)
                error = -4; 
                return;
            end

            theta_4 = - acos(arg4);                             %%%%%%%%%%%

            if (theta_4 > obj.max_joint_rot(4)) || (theta_4 < obj.min_joint_rot(4))
                error = -4; 
                return;
            end
            % ^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-^-
            
            % Elbow (desired) Position from alpha

            %v_sw = (W - S); % direction vector, v_sw, from shoulder to wrist1
            L_sw = norm(W - S); % direction nd==L_sw
            v_sw = (W - S) / L_sw; % unit vector from shoulder to wrist1, ^v_sw
            
            disp(v_sw);

            u = [v_sw(2); -v_sw(1); 0]'; % n _|_ u
            u = u / norm(u);

            v = cross(u , v_sw);% % v = n X u cross product
            %v = v / norm(v);
            
            u = u(:);
            v = v(:);

            cosbeta = ( L_sw^2 + L_2^2 - L_3^2 ) / ( 2  * L_sw * L_2 ); % co-sines law

            C = S + cosbeta * L_2 * v_sw; % center of the circle described by the elbow
            R = sqrt(1- cosbeta^2) * L_2; % radius of the circle described by the elbow

            % Depends on alpha
            E = C + R*(cosd(alpha)*u + sind(alpha)*v); % desired elbow position
            
            % unit vectors of arm links
            v_SE_n = (E - S) / L_2;                     %unit vector v_SE=(E-S)/norm(E-S)
            v_EW_n = (W - E) / norm(W - E);             % unit vector v_EW=(WE)/norm(W-E)
            v_SW_n = (W - S) / norm(W - S);                         % unit vector from Shouldr to wrist
            v_CE_n = (E - C) / norm(E - C);             %unit vector v_CE=(E-C)/norm(E-C)
            
            v_SW_n = v_SW_n(:);
            v_CE_n = v_CE_n(:);

            disp(v_SW_n);
            disp(v_CE_n);
            
            %%%% ROTATION THETA 4
            z4 = cross(v_SW_n , v_CE_n);
            y4 = v_EW_n;
            x4 = cross(y4 , z4);
            
            R04 = [x4, y4, z4];

            %%%%%%%%%%%%%% DEFINE th1, th2, th3 %%%%%%%%%%%%%%%%%%%

            R34 = [
                cosd(theta_4)  ,  -sind(theta_4)  ,  0 ;
                      0       ,        0        , -1 ;
                sind(theta_4)  ,   cosd(theta_4)  ,  0
            ];

            R03 = R04 * R34';

            % Compute thetas:
            theta_1 = [0,0];
            theta_2 = [0,0];
            theta_3 = [0,0];
            
            temp_th2 = sqrt(1-R03(2,3)^2); 
            
            for i=1 : 2
            
                theta_2(i) = atan2(temp_th2, R03(2,3));

                if(theta_2(i) == 0)         %Singularity
                    theta_1(i) = 0;
                    theta_3(i) = atan2d(R03(3,1), R03(3,2));

                    if (theta_3(i) > obj.max_joint_rot(3)) || (theta_3(i) < obj.min_joint_rot(3))
                        error = -3; 
                        return;
                    end
                else
                    if (theta_2(i) > obj.max_joint_rot(2)) || (theta_2(i) < obj.min_joint_rot(2))
                        error = -2; 
                        return;
                    end
    
                    theta_1(i) = atan2((-R03(3,3) / sin(theta_2(i))), (-(R03(1,3) / sin(theta_2(i)))));
    
                    if (theta_1(i) > obj.max_joint_rot(1)) || (theta_1(i) < obj.min_joint_rot(1))
                        error = -1; 
                        return;
                    end
    
                    theta_3(i) = atan2((-R03(2,2) / sin(theta_2(i))), (-(R03(2,1) / sin(theta_2(i)))));
                    
                    if (theta_3(i) > obj.max_joint_rot(3)) || (theta_3(i) < obj.min_joint_rot(3))
                        error = -3; 
                        return;
                    end

                end

                temp_th2 = -temp_th2;
            
            end
            
            %%%%%%%%%%%%%% DEFINE th1, th2, th3 %%%%%%%%%%%%%%%%%%%
        
            R47 = R04' * R07_des;

            % Compute thetas:
            theta_5 = [0,0];
            theta_6 = [0,0];
            theta_7 = [0,0];
            
            temp_th6 = sqrt(1-R47(2,3)^2);

            for i=1 : 2
            
                theta_6(i) = atan2(temp_th6, R47(2,3));

                if(theta_6(i) == 0)         %Singularity
                    theta_5(i) = 0;
                    theta_7(i) = atan2(R47(1,2), R47(3,2));

                    if (theta_7(i) > obj.max_joint_rot(7)) || (theta_7(i) < obj.min_joint_rot(7))
                        error = -7; 
                        return;
                    end
                else
                    if (theta_6(i) > obj.max_joint_rot(6)) || (theta_6(i) < obj.min_joint_rot(6))
                        error = -6; 
                        return;
                    end
    
                    theta_5(i) = atan2((R47(3,3) / sin(theta_6(i))), (-(R47(1,3) / sin(theta_6(i)))));
    
                    if (theta_5(i) > obj.max_joint_rot(5)) || (theta_5(i) < obj.min_joint_rot(5))
                        error = -5; 
                        return;
                    end
    
                    theta_7(i) = atan2((-R47(2,2) / sin(theta_6(i))), ((R47(2,1) / sin(theta_6(i)))));
                    
                    if (theta_7(i) > obj.max_joint_rot(7)) || (theta_7(i) < obj.min_joint_rot(7))
                        error = -3; 
                        return;
                    end

                end

                temp_th6 = -temp_th6;
            
            end
            
            % Define the thetas
            joints_theta = [
                            theta_1;
                            theta_2;
                            theta_3;
                            theta_4;
                            theta_5;
                            theta_6;
                            theta_7;
                            ];
            
            disp('DEBUG: ');
            disp(joints_theta);
            error = 1;
        end
        
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        %            JACOBIAN 
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

        function J = jacobian(obj, theta)
        
            T0_1 = obj.Transform_matrix(0.0, 0.0, obj.link_size(1), joints_theta(1));
            T1_2 = obj.Transform_matrix(0.0,  90, 0,                joints_theta(2));
            T2_3 = obj.Transform_matrix(0.0, -90, obj.link_size(2), joints_theta(3));
            T3_4 = obj.Transform_matrix(0.0,  90, 0,                joints_theta(4));
            T4_5 = obj.Transform_matrix(0.0, -90, obj.link_size(3), joints_theta(5));
            T5_6 = obj.Transform_matrix(0.0, -90, 0,                joints_theta(6));
            T6_7 = obj.Transform_matrix(0.0,  90, obj.link_size(4), joints_theta(7));

            % Compute the transformation matrix from the base to the end-effector
            T0 = eye(4); % Base frame
            T1 = T0 * T0_1;
            T2 = T1 * T1_2;
            T3 = T2 * T2_3;
            T4 = T3 * T3_4;
            T5 = T4 * T4_5;
            T6 = T5 * T5_6;
            T7 = T6 * T6_7; % End-effector frame
            
            % Extract the rotation matrices and position vectors
            p0 = T0(1:3, 4);
            p1 = T1(1:3, 4);
            p2 = T2(1:3, 4);
            p3 = T3(1:3, 4);
            p4 = T4(1:3, 4);
            p5 = T5(1:3, 4);
            p6 = T6(1:3, 4);
            p7 = T7(1:3, 4); % Position of the end-effector
        
            z0 = [0; 0; 1]; % Base frame z-axis
            z1 = T1(1:3, 3); % z-axis of joint 1
            z2 = T2(1:3, 3); % z-axis of joint 2
            z3 = T3(1:3, 3); % z-axis of joint 3
            z4 = T4(1:3, 3); % z-axis of joint 4
            z5 = T5(1:3, 3); % z-axis of joint 5
            z6 = T6(1:3, 3); % z-axis of joint 6
        
            % Compute the Jacobian columns
            J1 = [cross(z0, p7 - p0); z0];
            J2 = [cross(z1, p7 - p1); z1];
            J3 = [cross(z2, p7 - p2); z2];
            J4 = [cross(z3, p7 - p3); z3];
            J5 = [cross(z4, p7 - p4); z4];
            J6 = [cross(z5, p7 - p5); z5];
            J7 = [cross(z6, p7 - p6); z6];
        
            % Assemble the Jacobian matrix
            J = [J1 J2 J3 J4 J5 J6 J7];

        end
        
        function forward_jacobian(obj)
        end

        function inverse_jacobian(obj)
        end
        
        %%%%%%%%%%%%%%%%%%%%%%%%%
        %       Extra functions
        %%%%%%%%%%%%%%%%%%%%%%%%%
    
        function isReachable = check_reachability(obj, target_pos)
            % Compute the maximum reach of the arm
            max_reach = sum(obj.link_size);
            
            % Compute the minimum reach (assuming the arm can't compress further)
            min_reach = abs(obj.link_size(1) - obj.link_size(2) - obj.link_size(3) - obj.link_size(4));
            
            % Compute the distance from the base to the target position
            distance_to_target = norm(target_pos);
            
            % Check if the target is within the reach of the arm
            if distance_to_target <= max_reach && distance_to_target >= min_reach
                isReachable = true;
            else
                isReachable = false;
            end
        end

        % ---------- MATLAB TO COPPELIA
        
        function [des_pos] = conv_matlab2copp(obj, target_pos)
        end

        % ---------- COPPELIA TO MATLAB

        function [des_pos] = conv_copp2matlab(obj, target_pos)
        end

    end

end