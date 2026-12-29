function [target, grip] = tc_mode_select(T_m, v_r, v_est, a_m, share, p)
% Estimates tire grip from driveshaft torque and picks the slip target.
% T_m: driveshaft torque, v_r: rear wheel speed, v_est: car speed, a_m: acceleration,
% share: part of the grip left for driving, p: settings (mode_cfg in gt3_params.m)
persistent w T a s tgt
k  = p(8);   Ts = p(9);   r = p(10);   Jw = p(11);
s0 = v_r/max(v_est, 1) - 1;                 % measured slip
if isempty(w)                               % first reading
    w = v_r/r;  T = T_m;  a = a_m;  s = s0;  tgt = p(4);
end

% Smooth the measurements
w_old = w;
w = w + k*(v_r/r - w);                      % wheel speed (rad/s)
T = T + k*(T_m - T);                        % driveshaft torque (N*m)
a = a + k*(a_m - a);                        % car acceleration (m/s^2)
s = s + k*(s0 - s);                         % slip

% Grip estimate = driving force / load on the rear tires
Fx   = (T - Jw*(w - w_old)/Ts)/r;           % force at the road (N)
Fz   = p(12) + p(13)*a + p(14)*v_est^2;     % weight + load transfer + downforce (N)
grip = Fx/Fz/share;                         % corrected for the grip used by cornering

% Pick the slip target
switch p(1)
    case 1,    tgt = p(3);                  % Wet
    case 2,    tgt = p(4);                  % Dry
    case 3                                  % Auto
        if grip > p(6)
            tgt = p(4);
        elseif grip < p(5) && s > p(7)
            tgt = p(3);
        end
    otherwise, tgt = p(2);                  % fixed target
end
target = tgt;
