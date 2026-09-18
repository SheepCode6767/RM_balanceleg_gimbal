clear; clc;

J = 0.0306;
B = 0.276;
G = 0.773;
A = [0 1 0;
     -G / J -B / J 0;
     1 0 0];
Bmat = [0;
        1 / J;
        0];

Q = diag([80, 1.4, 2.1]);
R = 0.35;

K = lqr(A, Bmat, Q, R);

fprintf('Pitch vision torque-LQI gains:\n');
fprintf('K_angle    = %.6ff\n', K(1));
fprintf('K_rate     = %.6ff\n', K(2));
fprintf('K_integral = %.6ff\n', K(3));

disp('Paste into application/gimbal/pitch_vision_lqr.c:');
fprintf('#define PITCH_VISION_LQR_K_ANGLE      %.6ff\n', K(1));
fprintf('#define PITCH_VISION_LQR_K_RATE       %.6ff\n', K(2));
fprintf('#define PITCH_VISION_LQI_K_INTEGRAL   %.6ff\n', K(3));
