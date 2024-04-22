function [q_d, q_dot_d, q_ddot_d, pos_d] = trajectory_generator(t, trajectory_cart, dynamicalParameters, q_d_prev)
% Outputs:
%   q_d      = [q1; q2] joint positions (selected for continuity)
%   q_dot_d  = [q1_dot; q2_dot] joint velocities
%   q_ddot_d = [q1_ddot; q2_ddot] joint accelerations
%   pos_d    = [xd; yd] Cartesian desired position

dp = dynamicalParameters;
l1 = dp.Link1Length;
l2 = dp.Link2Length;

SAFE_MARGIN_OUTER = 0.10 * (l1 + l2);
SAFE_MARGIN_INNER = 0.10 * abs(l1 - l2);
MAX_CONDITION = 1e3;

% Extract trajectory parameters
%bias_x = trajectory_cart.xd.bias;
%freq_x = trajectory_cart.xd.freq;
%amp_x  = trajectory_cart.xd.amp;

%bias_y = trajectory_cart.yd.bias;
%freq_y = trajectory_cart.yd.freq;
%amp_y  = trajectory_cart.yd.amp;

% Some curves
% Small Ellipse
% bias_x = 0.25;
% freq_x = 0.05;   % 20 s period
% amp_x  = 0.03;   % x swings [0.22,0.28]
%
% bias_y = 0.25;
% freq_y = 0.10;   % 10 s period
% amp_y  = 0.02;   % y swings [0.23,0.27]

%figure 8
bias_x = trajectory_cart.xd.bias;
freq_x = trajectory_cart.xd.freq;
amp_x = trajectory_cart.xd.amp;

bias_y = trajectory_cart.yd.bias;
freq_y = trajectory_cart.yd.freq;
amp_y = trajectory_cart.yd.amp;

w_x = 2 * pi * freq_x;
w_y = 2 * pi * freq_y;

xd      = bias_x + amp_x * cos(w_x * t);
xd_dot  =        - amp_x * w_x * sin(w_x * t);
xd_ddot =        - amp_x * w_x^2 * cos(w_x * t);

yd      = bias_y + amp_y * sin(w_y * t);
yd_dot  =          amp_y * w_y * cos(w_y * t);
yd_ddot =        - amp_y * w_y^2 * sin(w_y * t);

pos_d = [xd; yd];

%verify workspace safety
r = norm([xd, yd]);
r_max = (l1 + l2) - SAFE_MARGIN_OUTER;
r_min = abs(l1 - l2) + SAFE_MARGIN_INNER;

if r > r_max || r < r_min
    error('Workspace violation at t=%.3f: Point (%.2f, %.2f) with r=%.2f exceeds safe range [%.2f, %.2f]',...
          t, xd, yd, r, r_min, r_max);
end

%inverse kinematics with continuity seelection
cos_q2 = (xd^2 + yd^2 - l1^2 - l2^2)/(2*l1*l2);
cos_q2 = min(max(cos_q2, -1), 1);  % Clamp for safety

q2_down = acos(cos_q2);
q2_up   = -acos(cos_q2);

%elbow-down
k1_down = l1 + l2*cos(q2_down);
k2_down = l2*sin(q2_down);
q1_down = atan2(yd, xd) - atan2(k2_down, k1_down);
q_down  = [q1_down; q2_down];

%elbow-up
k1_up = l1 + l2*cos(q2_up);
k2_up = l2*sin(q2_up);
q1_up = atan2(yd, xd) - atan2(k2_up, k1_up);
q_up  = [q1_up; q2_up];

if nargin < 4 || isempty(q_d_prev)
    %if no previous joint state provided, default to elbow-down
    q_d = q_down;
else
    %choose the configuration closer to the previous state
    if norm(q_down - q_d_prev) <= norm(q_up - q_d_prev)
        q_d = q_down;
    else
        q_d = q_up;
    end
end

q1_d = q_d(1);
q2_d = q_d(2);

%differential kinematics
J = [-l1*sin(q1_d) - l2*sin(q1_d+q2_d), -l2*sin(q1_d+q2_d);
      l1*cos(q1_d) + l2*cos(q1_d+q2_d),  l2*cos(q1_d+q2_d)];

if cond(J) > MAX_CONDITION
    error('Singularity approached at t=%.3f: Cond(J)=%.2e > %.1e',...
          t, cond(J), MAX_CONDITION);
end

%joint velocities
q_dot_d = J \ [xd_dot; yd_dot];

%jacobian derivative
q1_dot_d = q_dot_d(1);
q2_dot_d = q_dot_d(2);

J_dot = [-l1*cos(q1_d)*q1_dot_d - l2*cos(q1_d+q2_d)*(q1_dot_d+q2_dot_d), -l2*cos(q1_d+q2_d)*(q1_dot_d+q2_dot_d);
         -l1*sin(q1_d)*q1_dot_d - l2*sin(q1_d+q2_d)*(q1_dot_d+q2_dot_d), -l2*sin(q1_d+q2_d)*(q1_dot_d+q2_dot_d)];

%joint accelerations
q_ddot_d = J \ ([xd_ddot; yd_ddot] - J_dot * q_dot_d);

end






