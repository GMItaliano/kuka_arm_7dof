
%   main_program.m
%   Main program for the control of manipulators
%   Author: Luís Louro, llouro@dei.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt
%   % Copyright (C) 2024
%   2024/02/19
%--------------------------------------------------------------------------
% Before running this script, open the scenario in CoppeliaSim, e.g
% Do not run simulation!
%--------------------------------------------------------------------------
clear 
% need to choose the arm to control
%robot_name = 'UR10';
%robot_name = 'Kuka_LBRiisy';
robot_name = 'LBR_iiwa_14_R820';

% need to choose the gripper/hand
hand_name = 'RG2';

%Number of targets for each colour of box
LATA_SALSICHAS_1 = 1;
LATA_SALSICHAS_2 = 2;
LATA_SALSICHAS_3 = 3;
LATA_COGUMELOS_1 = 4;
LATA_COGUMELOS_2 = 5;
LATA_COGUMELOS_3 = 6;

%Number of positions in the shelfe
PRATELEIRA1_FRENTE1 = 1;
PRATELEIRA1_FRENTE2 = 2;
PRATELEIRA1_FRENTE3 = 3;
PRATELEIRA1_FRENTE4 = 4;
PRATELEIRA1_FRENTE5 = 5;
PRATELEIRA1_FRENTE6 = 6;
PRATELEIRA1_FRENTE7 = 7;
PRATELEIRA1_FRENTE8 = 8;
PRATELEIRA2_FRENTE1 = 9;
PRATELEIRA2_FRENTE2 = 10;
PRATELEIRA2_FRENTE3 = 11;
PRATELEIRA2_FRENTE4 = 12;
PRATELEIRA2_FRENTE5 = 13;
PRATELEIRA2_FRENTE6 = 14;
PRATELEIRA2_FRENTE7 = 15;
PRATELEIRA2_FRENTE8 = 16;
PRATELEIRA3_FRENTE1 = 17;
PRATELEIRA3_FRENTE2 = 18;
PRATELEIRA3_FRENTE3 = 19;
PRATELEIRA3_FRENTE4 = 20;
PRATELEIRA3_FRENTE5 = 21;
PRATELEIRA3_FRENTE6 = 22;
PRATELEIRA3_FRENTE7 = 23;
PRATELEIRA3_FRENTE8 = 24;
PRATELEIRA4_FRENTE1 = 25;
PRATELEIRA4_FRENTE2 = 26;
PRATELEIRA4_FRENTE3 = 27;
PRATELEIRA4_FRENTE4 = 28;
PRATELEIRA4_FRENTE5 = 29;
PRATELEIRA4_FRENTE6 = 30;
PRATELEIRA4_FRENTE7 = 31;
PRATELEIRA4_FRENTE8 = 32;
PRATELEIRA5_FRENTE1 = 33;
PRATELEIRA5_FRENTE2 = 34;
PRATELEIRA5_FRENTE3 = 35;
PRATELEIRA5_FRENTE4 = 36;
PRATELEIRA5_FRENTE5 = 37;
PRATELEIRA5_FRENTE6 = 38;
PRATELEIRA5_FRENTE7 = 39;
PRATELEIRA5_FRENTE8 = 40;
PRATELEIRA6_FRENTE1 = 41;
PRATELEIRA6_FRENTE2 = 42;
PRATELEIRA6_FRENTE3 = 43;
PRATELEIRA6_FRENTE4 = 44;
PRATELEIRA6_FRENTE5 = 45;
PRATELEIRA6_FRENTE6 = 46;
PRATELEIRA6_FRENTE7 = 47;
PRATELEIRA6_FRENTE8 = 48;

% Creation of a communication class object with the simulator
% Try to connect to simulator
% Output:
% sim - pointer to class simulator_interface
% error_sim = 1 - impossible to connect to simulator
[sim,error_sim] = simulator_interface();
if(error_sim==1)
    return;
end

%Creation of a communication class object with the manipulator arm
% Input:
% sim - pointer to class simulator_interface
% robot_name - name of arm CoppeliaSim model
% hand_name - name of hand CoppeliaSim model
% Output:
% robot_arm - pointer to class arm_interface
% error_sim = 1 - impossible to connect to simulator
[robot_arm,error_man] = arm_interface(sim,robot_name,hand_name);
if error_man == 1
    sim.terminate();
    return;
end

[error,timestep] = sim.get_simulation_timestep();
%get time step value (normally dt=50ms)
if error == 1
    sim.terminate();
    return;
end
[error,nJoints,Links,DistanceHand,MinPositionJoint,MaxPositionJoint] = robot_arm.get_RobotCharacteristics();
%nJoints - number of arm joints.
%Links - dimensions of the links between the axes of rotation
%DistanceHand - distance between the tip of the manipulator and the palm of
% the hand
%MinPositionJoint - array with minimum position for joint 1-6
%MaxPositionJoint - array with maximum position for joint 1-6
if error == 1
    sim.terminate();
    return;
end

%--------------------------------------------------------------------------
error = sim.move_conveyorbelt(); %Put the conveyor belt in motion
if error == 1
    sim.terminate();
    return;
end

error = robot_arm.open_hand(); %Initialize with hand opened
if error == 1
    sim.terminate();
    return;
end

start = tic;
m=1;
stop=0; 
%% ARM CONTROL INITIALIZATION

[~,ReadArmJoints] = robot_arm.get_joints();
curret_theta = 0;

% Initialize DH parameters for your robot arm
%[ a , alpha , d , theta]
 DH_params = [
             0  , 0     , Links(1)  , ReadArmJoints(1);
             0  , -90   , 0.0       , ReadArmJoints(2);
             0  , 90    , Links(2)  , ReadArmJoints(3);
             0  , 90    , 0.0       , ReadArmJoints(4);
             0  , -90   , Links(3)  , ReadArmJoints(5);
             0  , -90   , 0.0       , ReadArmJoints(6);
             0  , 90    , Links(4)  , ReadArmJoints(7)
             ];

[~, arm_pos] = robot_arm.get_robot_position;

% Initialize combined control object
control = arm_Kinematics(robot_arm, Links, MaxPositionJoint, MinPositionJoint, arm_pos);
pickNplace = pick_n_place(control, MaxPositionJoint, MinPositionJoint);

theta_steps = 20;
steps_count = 1;
steps_count2 = 1;

posi_sig_count = 0;
posi_sig_max = 0;
iterations = 0;

%% JACOBIAN and Obstacle avoidance

obs = [-0.650, -0.15, 1.275];
x_dot = [0.01; 0.02; 0.03; 0.01; 0.01; 0.01];       %desired ee velocity
k0 = 10;

%% FSM control 

st_idle = 0;
st_pick = 1;
st_place = 2;

sig_finished = 1;
sig_working = 0;
sig_picked = 0;

curr_st = 0;
next_st = 0;
prev_st = 0;

stage = st_idle;

go2targe = 0;
stg = 1;

%% CAN ORGANIZATION

can_order = [
            LATA_COGUMELOS_1 , PRATELEIRA3_FRENTE4;
            LATA_SALSICHAS_1 , PRATELEIRA2_FRENTE4;
            LATA_SALSICHAS_2 , PRATELEIRA4_FRENTE2;
            LATA_COGUMELOS_2 , PRATELEIRA3_FRENTE2;
            LATA_COGUMELOS_3 , PRATELEIRA3_FRENTE5;
            LATA_SALSICHAS_3 , PRATELEIRA2_FRENTE3
            ];

can_count = 1;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% LOOP
while stop==0
    %----------------------------------------------------------------------
    %% Robot interface
    % set and get information to/from vrep
    % avoid do processing in between ensure_all_data and trigger_simulation
    sim.ensure_all_data();

    % ReadArmJoints - get joint value (rad) for arm
    [error,ReadArmJoints] = robot_arm.get_joints();
    if error == 1
        sim.terminate();
        return;
    end

    % armPosition - get robot position
    [error,armPosition] = robot_arm.get_robot_position();
    if error == 1
        sim.terminate();
        return;
    end

    %get simulation time
    [error,sim_time] = sim.get_simulation_time();
    if error == 1
        sim.terminate();
        return;
    end 

    %trigger simulation step
    sim.trigger_simulation();
    %----------------------------------------------------------------------
    % --- YOUR CODE --- %
    
    curr_st = stage;
    
    if stage == st_place
       %% PLACE
       % val_hand = robot_arm.close_hand();
       % objectPosition - get target position
       [error,targetPosition]=sim.get_target_position(can_order(can_count,2));
        % etc 
        if error == 1
            sim.terminate();
            return;
        end
        
        if prev_st == st_idle
            signal_idle = 1;
        else
            signal_idle = 0;
        end
        
        switch stg
            case 1
                gain = 0.05;
                stg_1_pos = [targetPosition(1); 0.35; targetPosition(3)+0.2];
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, stg_1_pos , ReadArmJoints, 0, signal_idle);
            case 2
                gain = 0.2;
                stg_2_pos = [targetPosition(1);  targetPosition(2) ; targetPosition(3)+0.2];
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, targetPosition', ReadArmJoints, 0, signal_idle);                
            case 3
                 gain = 0.2;
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, targetPosition', ReadArmJoints, 0, signal_idle);
            case 4
                val_hand = robot_arm.open_hand();
                sig_picked = 0;
            case 5
                gain = 0.5;
                stg_4_pos = [targetPosition(1);  0.35 ; targetPosition(3)+0.2];
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, stg_4_pos, ReadArmJoints, 0, signal_idle);
                posi_sig_max = 10;
                % if error < 0
                %     stage = st_idle;
                % end

        end
        
        if error ~= 1
            fprintf("--> ERROR ocurred: #%d\n", error);  
            % if stg == 5             % RESET
            %         stage = st_idle;
            %         steps_count = 0;
            %         sig_finished = 1;
            %         sig_picked = 0;
            %         can_count = can_count + 1;
            %         sig_working = 0;
            %         stg = 1;
            %         %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            %         prev_st = curr_st;
            % end
        end
    
    
        [error_prox, prox_sig] = sim.get_conveyor_sensor_value;
        posi_sig = control.check_positions(ReadArmJoints, ee_pos, stage);   
    
        if posi_sig || override       % -> move to position
            %sig_working = 1;
            posi_sig_count = posi_sig_count + 1;
    
            if(posi_sig_count > 15 || override)

                if (steps_count < 5)
                    stg = stg + 1;
                    posi_sig_count = 1;
                    % fprintf("-- DEBUG: iterations: %d\n", iterations);
                    iterations = 0;
                else
                    
                    steps_count = 0;
                    sig_finished = 1;
                    sig_picked = 0;
                    can_count = can_count + 1;
                    sig_working = 0;
                    stg = 1;
                    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
                    prev_st = curr_st;
                    iterations = 0;
                    
                    if prox_sig
                        stage = st_pick;
                    else
                        stage = st_idle;
                    end

                end

                steps_count = steps_count + 1;
            end
        else
            sig_working = 1;
            gain = 0.01;
            iterations = iterations + 1;
        end
    


    elseif stage == st_pick         
        %% PICK
        % objectPosition - get object position
        [error,objectPosition]=sim.get_object_position(can_order(can_count,1));
        if error == 1
            sim.terminate();
            return;
        end
        
        switch stg
        
            case 1
                stg_1_pos = [objectPosition(1); objectPosition(2); 1.1];
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, stg_1_pos , ReadArmJoints, 1, 0);
                gain = 0.1;
            case 2
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, objectPosition', ReadArmJoints, 1, 0);    
                gain = 0.1;
            case 3
                val_hand = robot_arm.close_hand();
            % case 4
            %     stg_3_pos = [objectPosition(1); objectPosition(2); 1.1];
            %     [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, stg_3_pos, ReadArmJoints, 1, 0);
            %     gain = 0.01;
        end

        %[error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, objectPosition', ReadArmJoints, 1, 0);

        if error ~= 1
        
            fprintf("--> ERROR ocurred: #%d\n", error);

        end

        [error_prox, prox_sig] = sim.get_conveyor_sensor_value;
        posi_sig = control.check_positions(ReadArmJoints, ee_pos, stage);
                           

        if posi_sig        % -> move to position
            posi_sig_count = posi_sig_count + 1;

            if posi_sig_count > 30

                if steps_count > 2
                    sig_finished = 1;
                    sig_working = 0;
                    sig_picked = 1;
                    stg = 1;
                    steps_count = 0;
                    posi_sig_count = 0;

                    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%
                    prev_st = curr_st;
                    iterations = 0;
                    stage = st_place;
                else
                    stg = stg + 1;
                     posi_sig_count = 0;
                    steps_count = steps_count +1;
                end
            end
        else
            sig_working = 1;
            iterations = iterations + 1;
        end

    elseif stage == st_idle           %% IDLE
        %% IDLE
        [error, theta_sol, all_pos, ee_pos] = pickNplace.idle(armPosition, ReadArmJoints);

        if error ~= 1
        
            fprintf("--> ERROR ocurred: #%d\n", error);

        end

        disp(all_pos);

        [error_prox, prox_sig] = sim.get_conveyor_sensor_value;
        posi_sig = control.check_positions(ReadArmJoints, ee_pos, stage);

        if posi_sig                % -> move to position    
            posi_sig_count = posi_sig_count + 1;
            if posi_sig_count > 50 && prox_sig 
                posi_sig_count = 0;
                sig_finished = 1;
                sig_working = 0;
                steps_count = 0;
                stg = 1;
                prev_st = curr_st;
                iterations = 0;

                if ~sig_picked
                    next_st = st_pick;
                    stage = st_pick;
                else
                    next_st = st_place;
                    stage = st_place;
                end

            end
        else 
            if can_count >= 6
                printf("**END OF PICK and PLACE**\nNo more targets, returning to idle position\n");
            end
            sig_working = 1;
            gain = 0.1;
        end
    
    end


    %% MOVE ARM
    if sig_working            % move joints 
        curret_theta = curret_theta + (theta_sol - curret_theta)*gain;
        robot_arm.set_joints(curret_theta);
    end


    %% BUG
    if iterations > 400
        if curr_st == st_place
            % fprintf("RESET:: can count: %d\n ", can_count);
            % can_count = can_count + 1;
            % fprintf("RESET:: can count: %d\n ", can_count);

            override = 1;
        else
            stage = st_idle;
            posi_sig_count = 0;
            sig_finished = 1;
            sig_working = 0;
            steps_count = 0;
            stg = 1;
            prev_st = curr_st;
            iterations = 0;
        end
    else 
        override = 0;
    end

    m=m+1; 
    %----------------------------------------------------------------------
    %It allows to guarantee a minimum cycle time of 50ms for the
    %computation cycle in Matlab
    time = toc(start);
    if time<0.05
        pause(0.05-time);
    else
        pause(0.01);
    end
    start = tic;
    %----------------------------------------------------------------------
end
error = sim.terminate();