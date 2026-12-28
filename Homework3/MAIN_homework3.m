% Main script for Homework3
clear all 
close all
addpath(genpath('/Applications/coppeliaSim.app/Contents/Resources/programming/zmqRemoteApi/clients/matlab'));
addpath('Dynamics');

client = RemoteAPIClient();
sim = client.getObject('sim');

% Joint space configuration
qDH = [0, -pi/3, -pi/2, 0, 0, 0.6981 - pi, 0];

% Joint space limits
qMinDH = [-3.1416   -1.5708   -4.7124   -0.6792   -1.3963    -2.9671   -1.5708]'; %rad x7
qMaxDH = [3.1416    1.5708    1.5708   1.6708    1.3963    -0.1745    1.5708]'; %rad x7

[xd, dxd, ddxd] = trajectory();
[qd, dqd, ddqd] = inverse_kin(qDH', xd, dxd, ddxd);

controllore = 'PD_CG';
% controllore = 'DI';

[q, dq, tau] = controller(controllore, qDH', qd, dqd, ddqd);

% Modalita' sincrona (stepping): applica tutti e 7 i giunti nello stesso frame
% evitando gli scatti dovuti alla latenza ZMQ.
sim.setStepping(true);
simulator = SimProjectUtils(sim);

N = size(q, 1);
dT = 0.001;
step = 25; % 25 ms = dt di default di CoppeliaSim (40 FPS)

t_start = tic;
for k = 1:step:N
    simulator.moveLeftArm(q(k, :));
    sim.step();

    if k == 6501
        simulator.graspObject();
    elseif k == 8001
        simulator.releaseObject();
    end

    % Sincronizza al tempo reale senza accumulare ritardo
    t_wait = (k - 1) * dT - toc(t_start);
    if t_wait > 0
        pause(t_wait);
    end
end
simulator.moveLeftArm(q(end, :));
sim.step();

%% Useful function for robot dynamics 
% tau = zeros(7,1); 
% dq = zeros(7,1); 
% ddq = direct_dynamics([tau; qDH'; dq] ); 