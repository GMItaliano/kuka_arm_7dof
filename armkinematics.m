classdef armkinematics
    properties
        DH_params                   % D-H Parameters: [a, alpha, d, theta]
        num_joints
    end

    methods
        function obj = armkinematics(DH_params)
            % Constructor to initialize the D-H parameters
            obj.DH_params = DH_params;
            obj.num_joints = size(DH_params, 1);
        end
        
        function T = forward_kinematics(obj, joint_angles)
            % Initialize transformation matrix
            T = eye(4);
            % Compute the forward kinematics
            for i = 1:obj.num_joints
                a = obj.DH_params(i, 1);
                alpha = obj.DH_params(i, 2);
                d = obj.DH_params(i, 3);
                theta = joint_angles(i);
                T = T * obj.DH_transform(a, alpha, d, theta);
            end
        end
        
        function joint_angles = inverse_kinematics(obj, T_desired)
            % Numerical inverse kinematics using fsolve
            initial_guess = zeros(obj.num_joints, 1); % Initial guess for the joint angles
            options = optimoptions(@fsolve, 'Display', 'off', 'OptimalityTolerance', 1e-6);
            joint_angles = fsolve(@(theta) obj.ik_objective(theta, T_desired), initial_guess, options);
        end
        
        function trajectory = predict_movement(obj, theta_start, theta_end, steps)
            % Predict the joint angles trajectory using linear interpolation
            trajectory = zeros(length(theta_start), steps);
            for i = 1:length(theta_start)
                trajectory(i, :) = linspace(theta_start(i), theta_end(i), steps);
            end
        end
        
        function trajectory = move_to_position(obj, xyz_start, xyz_end, steps)
            % Move from one XYZ position to another
            T_start = eye(4); % Define the initial transformation matrix
            T_start(1:3, 4) = xyz_start(:); % Set the initial XYZ position
            
            T_end = eye(4); % Define the final transformation matrix
            T_end(1:3, 4) = xyz_end(:); % Set the final XYZ position
            
            % Get the initial and final joint angles using inverse kinematics
            theta_start = obj.inverse_kinematics(T_start);
            theta_end = obj.inverse_kinematics(T_end);
            
            % Predict the movement trajectory
            trajectory = obj.predict_movement(theta_start, theta_end, steps);
        end
    end

    methods (Static)
        function T = DH_transform(a, alpha, d, theta)
            % Compute the individual transformation matrix using modified D-H parameters
            % a: link length
            % alpha: link twist
            % d: link offset
            % theta: joint angle
            T = [cos(theta) -sin(theta) 0 a;
                 sin(theta)*cos(alpha) cos(theta)*cos(alpha) -sin(alpha) -sin(alpha)*d;
                 sin(theta)*sin(alpha) cos(theta)*sin(alpha) cos(alpha) cos(alpha)*d;
                 0 0 0 1];
        end
    end
    
    methods (Access = private)
        function error = ik_objective(obj, theta, T_desired)
            % Objective function for inverse kinematics
            T_current = obj.forward_kinematics(theta);
            error = T_current(1:3, 4) - T_desired(1:3, 4); % Error in end-effector position
        end
    end
end
