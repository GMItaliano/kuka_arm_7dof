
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


%% FSM control 

st_idle = 0;
st_pick = 1;
st_place = 2;

sig_finished = 1;
sig_working = 0;

curr_st = 0;
next_st = 0;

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

    % objectPosition - get object position
    [error,objectPosition]=sim.get_object_position(LATA_COGUMELOS_1);
    if error == 1
        sim.terminate();
        return;
    end

    % objectPosition - get target position
    [error,targetPosition]=sim.get_target_position(PRATELEIRA1_FRENTE1);
    % etc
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
    if(sig_finished)
        curr_st = next_st;
        sig_working = 1;
        sig_finished = 0;
    end
    
    if(~sig_finished && sig_working)
        
        switch (curr_st)
            case st_idle

                [error, theta_sol, all_pos, ee_pos] = pickNplace.idle(armPosition, ReadArmJoints);

                if error ~= 1
                
                    fprintf("--> ERROR ocurred: #%d\n", error);

                end

                disp(all_pos);

                [error_prox, prox_sig] = sim.get_conveyor_sensor_value;
                posi_sig = control.check_positions(ReadArmJoints, ee_pos);

                if ~posi_sig          % -> move to position
                    robot_arm.set_joints(theta_sol);
                else                    % -> change state
                    sig_finished = 1;
                    if prox_sig
                        next_st = st_pick;
                    end
                end
                
            case st_pick
                
                [error, theta_sol, ee_pos] = pickNplace.move2pickNplace(armPosition, objectPosition', ReadArmJoints, 1, 0);

                if error ~= 1
                
                    fprintf("--> ERROR ocurred: #%d\n", error);

                end

                disp(all_pos);

                [error_prox, prox_sig] = sim.get_conveyor_sensor_value;
                posi_sig = control.check_positions(ReadArmJoints, ee_pos);
                
                

                if posi_sig            % -> move to position
                    robot_arm.set_joints(theta_sol);
                else                    % -> change state % NOT FINAL JUST TEST
                    sig_finished = 1;
                    next_st = idle;
                end

            case st_place
        end
    
    end
    
    



    % [error, value] = sim.get_conveyor_sensor_value;
    % 
    % [error, theta_sol, all_pos] = pickNplace.idle(armPosition, ReadArmJoints);
    % 
    % disp(all_pos);
    % 
    % robot_arm.set_joints(theta_sol);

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