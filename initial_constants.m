function constants = initial_constants()

    % ===== Các hằng số vật lý =====
    Ix = 0.0034;  Iy = 0.0034;  Iz = 0.006;
    m  = 0.698;   g  = 9.81;    Jtp = 1.302e-6;
    Ts = 0.1;

    % ===== Trọng số MPC =====
    Q = diag([10 10 10]);   S = diag([10 10 10]);   R = diag([10 10 10]);

    % ===== Đặc tính động cơ/khung =====
    ct = 7.6184e-08 * (60/(2*pi))^2;
    cq = 2.6839e-09 * (60/(2*pi))^2;
    l  = 0.171;

    % ===== Tham số điều khiển =====
    controlled_states = 3;
    hz = 4;
    innerDyn_length = 4;
    px = [-1 -2]; py = [-1 -2]; pz = [-1 -2];

    % ===== Cấu hình quỹ đạo/obstacles (dùng cho RRT) =====
    H_cruise = 3.0;                        % độ cao hành trình H (m)
    radars   = [                           % các “vùng radar” (đĩa 2D)
       -1.0  1.5  0.9
        1.8  2.4  1.0
       -2.5 -0.5  0.8
        2.5 -1.5  0.9
    ];                                     % mỗi hàng: [xc yc r]
    bounds   = [-6 6 -6 6];                % khung vẽ [xmin xmax ymin ymax]

    % ===== Khác =====
    trajectory = 1;                        % giữ để tương thích
    omega_min = 110*pi/3;
    omega_max = 860*pi/3;
    C_cm = [0 0 0 0 0 0 1 0 0;
            0 0 0 0 0 0 0 1 0;
            0 0 0 0 0 0 0 0 1];

    % ===== Lưu toàn bộ vào Map =====
    keySet = {'Ix','Iy','Iz','m','g','Jtp','Ts','Q','S','R', ...
              'ct','cq','l','controlled_states','hz','innerDyn_length', ...
              'px','py','pz','trajectory','omega_min','omega_max','C_cm', ...
              'H_cruise','radars','bounds'};

    constants_list = {Ix, Iy, Iz, m, g, Jtp, Ts, Q, S, R, ...
                      ct, cq, l, controlled_states, hz, innerDyn_length, ...
                      px, py, pz, trajectory, omega_min, omega_max, C_cm, ...
                      H_cruise, radars, bounds};

    constants = containers.Map(keySet, constants_list);
end
