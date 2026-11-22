clc;
dataLeft = iddata(Angular_velocityLeft.Data, input_voltage.Data, 0.02);
transfer_functionLeft = tfest(dataLeft, 1, 0);
disp(transfer_functionLeft);


dataRight = iddata(Angular_velocityRight.Data, input_voltage.Data, 0.02);
transfer_functionRight = tfest(dataRight, 1, 0);
disp(transfer_functionRight);


%%Tangent Method



clc;
close all;
Ts = 0.02;

u = input_voltage.Data(:);
yL = Angular_velocityLeft.Data(:);
yR = Angular_velocityRight.Data(:);

t = (0:length(u)-1)'*Ts;

%%LEFT MOTOR

V = mean(u);

% Steady-state RPM
RPMss_L = mean(yL(end-50:end));

% Gain
K_L = RPMss_L/V;

% Smooth response
yL_smooth = smoothdata(yL,'sgolay',11);

% Calculate slope
slope_L = gradient(yL_smooth,Ts);

% Maximum slope
[maxSlope_L,index_L] = max(slope_L);

% Time constant using tangent
tau_L = (RPMss_L-yL_smooth(index_L))/maxSlope_L;

% Transfer function
s = tf('s');
G_L = K_L/(tau_L*s+1);


%%RIGHT MOTOR

RPMss_R = mean(yR(end-50:end));

K_R = RPMss_R/V;

yR_smooth = smoothdata(yR,'sgolay',11);

slope_R = gradient(yR_smooth,Ts);

[maxSlope_R,index_R] = max(slope_R);

tau_R = (RPMss_R-yR_smooth(index_R))/maxSlope_R;

G_R = K_R/(tau_R*s+1);


%%DISPLAY RESULTS

disp('Left motor transfer function:');
G_L

disp('Right motor transfer function:');
G_R

fprintf('Left: K = %.4f, tau = %.4f seconds\n',K_L,tau_L);
fprintf('Right: K = %.4f, tau = %.4f seconds\n',K_R,tau_R);


fprintf('Left maximum slope time = %.4f s\n',t(index_L));
fprintf('Left RPM at tangent point = %.4f\n',yL_smooth(index_L));
fprintf('Left maximum slope = %.4f RPM/s\n',maxSlope_L);

fprintf('\nRight maximum slope time = %.4f s\n',t(index_R));
fprintf('Right RPM at tangent point = %.4f\n',yR_smooth(index_R));
fprintf('Right maximum slope = %.4f RPM/s\n',maxSlope_R);

%%PLOTS

figure;

subplot(2,1,1);
plot(t,yL,'b');
hold on;
plot(t,yL_smooth,'k','LineWidth',1.2);
plot(t(index_L),yL_smooth(index_L),'ro');
yline(RPMss_L,'r--');
grid on;
title('Left Motor Tangent Method');
xlabel('Time (s)');
ylabel('RPM');

subplot(2,1,2);
plot(t,yR,'b');
hold on;
plot(t,yR_smooth,'k','LineWidth',1.2);
plot(t(index_R),yR_smooth(index_R),'ro');
yline(RPMss_R,'r--');
grid on;
title('Right Motor Tangent Method');
xlabel('Time (s)');
ylabel('RPM');



K = 6.3666;       % Your identified motor gain
tau = 0.2232;     % Your identified time constant

G_R = tf(K,[tau 1]);

dcgain(G_R)
pole(G_R)
step(G_R)
grid on