%% Eagle-1 roll rate loop analysis
% started this to understand why the D-term was oscillating with the old
% complementary filter, ended up being quite useful for the mahony retune.
%
% requires: Control System Toolbox
% run section by section (Ctrl+Enter), not all at once

clear; close all; clc;

%% plant model — roll dynamics
% linearised about hover. rolling motion: I_xx * phi_ddot = tau_roll
% so transfer function from torque to roll rate is 1/(I_xx*s)

% physical params — I_xx measured by CAD, close enough
I_xx = 2.32e-3;  % kg.m^2
I_yy = 2.47e-3;
I_zz = 4.15e-3;

m = 0.640;   % kg AUW
L = 0.125;   % arm length, motor to CoM

P_roll = tf(1, [I_xx, 0]);
fprintf('roll plant: 1/(%.4f s)\n', I_xx);

%% motor model
% first-order with time constant from step response measurement
% measured tau_motor ~35ms from throttle step on bench (with props)
% without props it's faster (~20ms) but props matter

tau_motor = 0.035;
M = tf(1, [tau_motor, 1]);
fprintf('motor bandwidth: %.1f Hz\n', 1/(2*pi*tau_motor));

%% loop delays
% all the things adding delay between rate error and motor response:
%   - IMU DLPF at 98Hz adds ~1.6ms group delay
%   - AHRS computation: 1 sample at 1kHz = 1ms  
%   - PID loop: 1 sample at 500Hz = 2ms
%   - DSHOT frame: ~0.5ms

T_dlpf  = 1/(2*pi*98);
T_ahrs  = 0.001;
T_pid   = 0.002;
T_dshot = 0.0005;
T_total = T_dlpf + T_ahrs + T_pid + T_dshot;

fprintf('total loop delay: %.2f ms\n', T_total*1e3);

% pade approximation for delay (3rd order is good enough)
[n_p, d_p] = pade(T_total, 3);
D_delay = tf(n_p, d_p);

%% D-term LPF
% first-order butterworth at 90Hz
wc_d   = 2*pi*90;
F_dlpf = tf(wc_d, [1, wc_d]);

%% PID controller
% current v1.3.0 gains
Kp = 42.0;
Ki = 80.0;
Kd = 18.0;

% normalise — PID output range is +-500, motor mixer expects +-1
% (actual scaling happens in mixer with 1/PID_OUTPUT_MAX)
scale = 1/500;
Kp_n = Kp * scale;
Ki_n = Ki * scale;
Kd_n = Kd * scale;

C_P = Kp_n;
C_I = tf(Ki_n, [1, 0]);
C_D = tf([Kd_n 0], 1) * F_dlpf;
C   = C_P + C_I + C_D;

%% open loop and stability margins
L_ol = C * M * P_roll * D_delay;

[Gm, Pm, Wcg, Wcp] = margin(L_ol);
fprintf('\nstability margins:\n');
fprintf('  gain margin:  %.1f dB (at %.1f Hz)\n', 20*log10(Gm), Wcg/(2*pi));
fprintf('  phase margin: %.1f deg (at %.1f Hz)\n', Pm, Wcp/(2*pi));

% want PM > 35 deg and GM > 6dB for decent robustness
if Pm > 35 && 20*log10(Gm) > 6
    fprintf('  -> looks stable\n');
else
    fprintf('  -> WARNING: margins look tight\n');
end

%% closed loop step response
T_cl = feedback(L_ol, 1);

S = stepinfo(T_cl);
fprintf('\nstep response:\n');
fprintf('  rise time:     %.1f ms\n', S.RiseTime*1e3);
fprintf('  settling time: %.1f ms\n', S.SettlingTime*1e3);
fprintf('  overshoot:     %.1f%%\n',  S.Overshoot);

%% plots

figure('Name', 'Eagle-1 roll rate analysis', 'Position', [50 50 1200 800]);

% step response
subplot(2,3,1);
t = 0:0.0005:0.25;
step(T_cl, t);
title('step response');
xlabel('time (s)'); ylabel('roll rate (norm)');
grid on;

% bode - open loop
subplot(2,3,2);
margin(L_ol);
title('open loop bode + margins');
grid on;

% bode - closed loop  
subplot(2,3,3);
opts = bodeoptions;
opts.FreqUnits = 'Hz';
bodeplot(T_cl, {2*pi, 2*pi*500}, opts);
title('closed loop bode');
grid on;

% root locus (Kp variation, Ki=Kd=0 for clarity)
subplot(2,3,4);
rlocus(M * P_roll * D_delay);
title('root locus (Kp sweep)');
axis([-800 100 -500 500]);
grid on;

% D-filter bandwidth comparison
% this was the main thing I wanted to check — how much does LPF cutoff
% affect step response? 
subplot(2,3,5);
cutoffs = [30 60 90 150];
cols = {'r' 'm' 'b' 'g'};
hold on;
for k = 1:length(cutoffs)
    wc_k = 2*pi*cutoffs(k);
    F_k  = tf(wc_k, [1 wc_k]);
    C_k  = C_P + C_I + tf([Kd_n 0],1)*F_k;
    T_k  = feedback(C_k*M*P_roll*D_delay, 1);
    [y,t2] = step(T_k, t);
    plot(t2*1e3, y, cols{k}, 'LineWidth', 1.5, ...
         'DisplayName', sprintf('%d Hz', cutoffs(k)));
end
yline(1, 'k--');
xlabel('time (ms)'); ylabel('roll rate');
title('D LPF cutoff comparison');
legend; grid on; xlim([0 150]);

% note: 90Hz ended up being the sweet spot. 30Hz was too sluggish (step
% response looks round and slow), 150Hz allowed too much noise through
% and started oscillating at high throttle.

% sensitivity
subplot(2,3,6);
S_func = feedback(1, L_ol);
bodeplot(S_func, {2*pi, 2*pi*300}, opts);
title('sensitivity S(s)');
grid on;

sgtitle('Eagle-1 v1.3.0 — roll rate loop');

%% thrust curve (EMAX RS2205 2300KV @ 4S)
% measured on a stand with a kitchen scale. not super accurate but gives
% the right shape.

% [throttle%, thrust_g]
thr = [10  20  30  40  50  60  70  80  90  100];
thr_g = [45 115 220 350 480 600 700 780 830 855];

% quadratic fit
p = polyfit(thr, thr_g, 2);
fprintf('\nthrust model: T = %.4f u^2 + %.4f u + %.4f g\n', p(1), p(2), p(3));

% hover per motor = AUW/4 = 640/4 = 160g
hover_thr = (-p(2) - sqrt(p(2)^2 - 4*p(1)*(p(3)-160))) / (2*p(1));
fprintf('hover throttle: %.1f%%\n', hover_thr);
fprintf('T:W at 100%%: %.2f:1\n', thr_g(end)*4/640);

figure('Name', 'thrust curve');
u_fit = linspace(0, 100, 200);
plot(thr, thr_g, 'ro', 'MarkerSize', 8); hold on;
plot(u_fit, polyval(p, u_fit), 'b-', 'LineWidth', 2);
yline(160, 'k--', 'hover (160g/motor)');
xline(hover_thr, 'r--', sprintf('%.0f%%', hover_thr));
xlabel('throttle %'); ylabel('thrust g');
title('RS2205 2300KV @ 4S thrust curve');
legend('measured', 'quad fit'); grid on;

% TODO: the model doesn't quite match at very low throttle (<15%)
% probably because the motor isn't in steady state during those measurements
% doesn't really matter for control analysis but would be good to fix

fprintf('\ndone\n');
