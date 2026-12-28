function  Attr_Viscoso = friction_vec(dqDH)
% Returns the friction vector F dq
% Input:
%            dq: joint velocity vector (composed of 8 elements)
% Output:  
%            F*dq: 7x1 friction torque vector 


Attr_Viscoso = [25.4885*dqDH(1)
                33.4885*dqDH(2)
                47.1106*dqDH(3)
                42.3273*dqDH(4)
                1.77025*dqDH(5)
                5.13204*dqDH(6)
                1.13629*dqDH(7)];
