function V = run_simulation(P)
    % run_simulation: Simulates a double pendulum with LQI control and returns a performance metric
    % Input:
    %   P - 4x1 vector of parameters [q_pos, q_vel, q_int, r_ctrl]
    %       q_pos: Weight for position errors in Q(1,1) and Q(2,2)
    %       q_vel: Weight for velocity errors in Q(3,3) and Q(4,4)
    %       q_int: Weight for integral errors in Q(5,5) and Q(6,6)
    %       r_ctrl: Weight for control inputs in R(1,1) and R(2,2)
    % Output:
    %   V - Scalar performance metric (time-averaged integral of squared error)

    % Extract parameters from P
    q_pos = P(1);   % Weight for position errors
    q_vel = P(2);   % Weight for velocity errors
    q_int = P(3);   % Weight for integral errors
    r_ctrl = P(4);  % Weight for control inputs

    % Parameters
    trq_max = 1.5;              % Maximum torque (Nm)
    spd_max = 50/60*2*pi;       % Maximum angular velocity (rad/s)
    spd_coef = 2;               % Torque scaling coefficient

    % Link lengths
    l1 = 0.5;                   % m
    l2 = 0.5;                   % m

    % Center of mass distances
    lc1 = 0.25;                 % m
    lc2 = 0.25;                 % m

    % Masses
    m1 = 0.1;                   % kg
    m2 = 0.1;                   % kg

    % Inertias
    I1 = 0.001;                 % kg*m^2
    I2 = 0.001;                 % kg*m^2

    b1 = 0.1;                   % Damping at joint 1
    b2 = 0.1;                   % Damping at joint 2

    % Gravity
    g = 9.81;                   % m/s^2

    % Initial conditions
    x = [pi/2-0.1; pi/2-0.1; 0; 0]*0;  % Initial state (angles and velocities)
    u = [0; 0];                        % Initial control input
    z = [0; 0];                        % Initial integral state

    % Simulation parameters
    Nsim = 1000000;                    % Number of simulation steps
    Ts = 0.001;                        % Time step (s)
    r = [pi/2; pi/2; 0; 0];           % Reference state (q1, q2, qd1, qd2)

    % Initialize performance metric
    error_sum = 0;

    % Simulation loop
    for n = 1:Nsim
        % States
        q1 = x(1);
        q2 = x(2);
        qd1 = x(3);
        qd2 = x(4);

        % Trig terms
        c2 = cos(q2);
        s2 = sin(q2);

        % Mass matrix elements
        M11 = I1 + I2 + m1*lc1^2 + m2*(l1^2 + lc2^2 + 2*l1*lc2*c2);
        M12 = I2 + m2*(lc2^2 + l1*lc2*c2);
        M22 = I2 + m2*lc2^2;
        Delta = M11*M22 - M12^2;

        invM11 = M22 / Delta;
        invM12 = -M12 / Delta;
        invM21 = -M12 / Delta;
        invM22 = M11 / Delta;

        % Coriolis terms
        h = -m2*l1*lc2*s2;
        C11 = h*qd2;
        C12 = h*(qd1 + qd2);
        C21 = -h*qd1;
        C22 = 0;

        % Coriolis/centrifugal vector
        h1 = -m2*l1*lc2*s2*(2*qd1*qd2 + qd2^2);
        h2 = m2*l1*lc2*s2*qd1^2;

        % Gravity vector
        G1 = (m1*lc1 + m2*l1)*g*cos(q1) + m2*lc2*g*cos(q1 + q2);
        G2 = m2*lc2*g*cos(q1 + q2);

        % Friction
        fric1 = -b1 * qd1;
        fric2 = -b2 * qd2;
        F1 = b1;
        F2 = b2;

        % Build A matrix
        A = zeros(4,4);
        A(1,3) = 1;
        A(2,4) = 1;
        A(3,3) = invM11 * (-C11 - F1) + invM12 * (-C21);
        A(3,4) = invM11 * (-C12) + invM12 * (-C22 - F2);
        A(4,3) = invM21 * (-C11 - F1) + invM22 * (-C21);
        A(4,4) = invM21 * (-C12) + invM22 * (-C22 - F2);

        % Build B matrix
        B = zeros(4,2);
        B(3,1) = invM11;
        B(3,2) = invM12;
        B(4,1) = invM21;
        B(4,2) = invM22;

        % Build bias (gravity effect)
        bias = [0; 0; -invM11*G1 - invM12*G2; -invM21*G1 - invM22*G2];

        % LQI controller
        q21 = l2/sqrt(l1^2 + l2^2 + 1.5*l1*l2*cos(q2));

        % Build Q and R matrices using P
        Q = eye(6);
        Q(1,1) = q_pos;
        Q(2,2) = q_pos * q21;
        Q(3,3) = q_vel;
        Q(4,4) = q_vel * q21;
        Q(5,5) = q_int;
        Q(6,6) = q_int * q21;

        R = eye(2) * r_ctrl;
        R(2,2) = r_ctrl * q21;
        % Check definiteness
        if any(eig(R) <= 0) || any(eig(Q) <= 0)
            V = 1e6;  % Penalize bad sample
            return;
        end

        % % Try to compute dlqr
        % try
        %     [K, ~, ~] = dlqr(Aa, Ba, Q, R);
        % catch
        %     V = 1e6;  % Penalize unstable systems
        %     return;
        % end

        % Discretize system
        [Ad, Bd] = c2d(A, B, Ts);
        C = [1 0 0 0; 0 1 0 0];
        Aa = [Ad, zeros(4,2); -C, eye(2)];
        Ba = [Bd; zeros(2)];

        % Compute LQR gain
        [K, ~, ~] = dlqr(Aa, Ba, Q, R);
        KP = K(:,1:4);
        KI = K(:,5:6);

        % Compute control input
        e = r - x;
        int = KI * C * e;
        z = z + int;
        u = -(KP * (-e) + z);

        % Torque saturation
        trq_max_1 = min((spd_max - abs(x(3))) * spd_coef, trq_max);
        trq_max_2 = min((spd_max - abs(x(4))) * spd_coef, trq_max);

        z(1) = min(z(1), trq_max_1 * 2);
        z(1) = max(z(1), -trq_max_1 * 2);
        z(2) = min(z(2), trq_max_2 * 2);
        z(2) = max(z(2), -trq_max_2 * 2);

        sat = 0;
        if u(1) > trq_max_1
            u(1) = trq_max_1;
            if int(1) > 0
                z(1) = z(1) - int(1);
                sat = 1;
            end
        end
        if u(1) < -trq_max_1
            u(1) = -trq_max_1;
            if int(1) < 0
                z(1) = z(1) - int(1);
                sat = 1;
            end
        end
        if u(2) > trq_max_2
            u(2) = trq_max_2;
            if int(2) > 0
                z(2) = z(2) - int(2);
                sat = 1;
            end
        end
        if u(2) < -trq_max_2
            u(2) = -trq_max_2;
            if int(2) < 0
                z(2) = z(2) - int(2);
                sat = 1;
            end
        end

        u(1) = min(u(1), trq_max_1);
        u(1) = max(u(1), -trq_max_1);
        u(2) = min(u(2), trq_max_2);
        u(2) = max(u(2), -trq_max_2);

        tau1 = u(1);
        tau2 = u(2);

        % Net torques
        tauhat1 = tau1 - h1 - G1 + fric1;
        tauhat2 = tau2 - h2 - G2 + fric2;

        % Accelerations
        qdd1 = (M22 * tauhat1 - M12 * tauhat2) / Delta;
        qdd2 = (-M12 * tauhat1 + M11 * tauhat2) / Delta;

        % State derivative
        dx = [qd1; qd2; qdd1; qdd2];

        % Update state
        x = x + dx * Ts;

        % Accumulate squared error for performance metric
        error_sum = error_sum + sum((r - x).^2);
    end

    % Compute final performance metric (time-averaged ISE)
    V = error_sum / Nsim;
end
