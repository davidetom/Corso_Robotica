function [ddqDH] = direct_dynamics(u)
% Returns the direct dynamics of the robot
% Input: 
%			 u (21x1) composed as follows: 
%               tau:  joint torques vector (composed of 7 elements)
%                q: joint configuration vector (composed of 7 elements)
%                dq: joint velocity vector (composed of 7 elements)
% Output: 
% 			 ddq: joint acceleration vector (composed of 7 elements)

tau(:, 1) = u(1:7);
qDH(:, 1) = u(8:14);
dqDH(:, 1) = u(15:21);


Bq = inertia_mat(qDH);

centr_cor(:,1) = centrifugal_coriolis_vec(qDH, dqDH);
friction(:,1) = friction_vec(dqDH);
gravity(:,1) = gravity_vec(qDH);

ddqDH = Bq^-1*(tau-centr_cor-friction-gravity);



