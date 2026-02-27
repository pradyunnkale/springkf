function [x_new, P_new] = ekf(spring_e, xn, P, un, yn, C, Q, R, m, c, dt)
    pos = xn(1);
    k = xn(3);
    
    F = [0, 1, 0; ...
        -k/m, -c/m, -pos/m; ...
        0, 0, 0];
    
    Fd = expm(F*dt);

    x_pred = rk4(spring_e, xn, un, dt);
    
    P_pred = Fd * P * Fd' + Q;
    K = P_pred * C' / (C * P_pred * C' + R);
    x_new = x_pred + K * (yn - C * x_pred);
    P_new = (eye(3) - K * C) * P_pred;
end