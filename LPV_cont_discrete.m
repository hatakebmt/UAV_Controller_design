function [Ad, Bd, Cd, Dd, x_dot, y_dot, z_dot, phi, phi_dot, theta, theta_dot, psi, psi_dot] = LPV_cont_discrete(states)
    % Mô hình LPV (Linear Parameter-Varying) cho chuyển động quay quanh 3 trục
    
    % ===== Lấy các hằng số từ hàm initial_constants() =====
    constants = initial_constants(); % Lấy tất cả hằng số từ Map
    Ix  = constants('Ix');   % Mô men quán tính quanh trục X [kg·m^2]
    Iy  = constants('Iy');   % Mô men quán tính quanh trục Y [kg·m^2]
    Iz  = constants('Iz');   % Mô men quán tính quanh trục Z [kg·m^2]
    Jtp = constants('Jtp');  % Mô men quán tính của cánh quạt [N·m·s^2 = kg·m^2]
    Ts  = constants('Ts');   % Chu kỳ lấy mẫu [s]

    % ===== Gán các giá trị trạng thái từ vector "states" =====
    % Trạng thái: [u, v, w, p, q, r, x, y, z, phi, theta, psi]
    u     = states(1);   % Vận tốc tịnh tiến theo trục X thân máy bay [m/s]
    v     = states(2);   % Vận tốc tịnh tiến theo trục Y thân máy bay [m/s]
    w     = states(3);   % Vận tốc tịnh tiến theo trục Z thân máy bay [m/s]
    p     = states(4);   % Tốc độ quay quanh trục X [rad/s]
    q     = states(5);   % Tốc độ quay quanh trục Y [rad/s]
    r     = states(6);   % Tốc độ quay quanh trục Z [rad/s]
    phi   = states(10);  % Góc lăn (roll) [rad]
    theta = states(11);  % Góc ngẩng (pitch) [rad]
    psi   = states(12);  % Góc hướng (yaw) [rad]

    % Biến toàn cục lưu tổng tốc độ quay của động cơ
    global omega_total;

    %% ===== Ma trận quay từ vận tốc thân sang vận tốc trong hệ tọa độ quán tính =====
    % R_matrix biến đổi [u; v; w] sang [x_dot; y_dot; z_dot]
    R_matrix = [ cos(theta)*cos(psi),  sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi),  cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
                 cos(theta)*sin(psi),  sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi),  cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
                -sin(theta),           sin(phi)*cos(theta),                              cos(phi)*cos(theta) ];

    % Vận tốc trong hệ tọa độ quán tính
    x_dot = R_matrix(1,:) * [u; v; w]; % Tốc độ dịch chuyển trục X
    y_dot = R_matrix(2,:) * [u; v; w]; % Tốc độ dịch chuyển trục Y
    z_dot = R_matrix(3,:) * [u; v; w]; % Tốc độ dịch chuyển trục Z

    %% ===== Ma trận biến đổi từ tốc độ góc p,q,r sang tốc độ thay đổi góc Euler =====
    % T_matrix biến đổi [p; q; r] sang [phi_dot; theta_dot; psi_dot]
    T_matrix = [ 1,  sin(phi)*tan(theta),   cos(phi)*tan(theta);
                 0,  cos(phi),             -sin(phi);
                 0,  sin(phi)*sec(theta),   cos(phi)*sec(theta) ];

    % Tốc độ thay đổi các góc Euler
    phi_dot   = T_matrix(1,:) * [p; q; r]; % Tốc độ thay đổi góc roll
    theta_dot = T_matrix(2,:) * [p; q; r]; % Tốc độ thay đổi góc pitch
    psi_dot   = T_matrix(3,:) * [p; q; r]; % Tốc độ thay đổi góc yaw

    %% ===== Các phần tử phụ để xây dựng ma trận trạng thái A =====
    A12 = 1;
    A24 = -omega_total * Jtp / Ix;
    A26 = theta_dot * (Iy - Iz) / Ix;
    A34 = 1;
    A42 = omega_total * Jtp / Iy;
    A46 = phi_dot * (Iz - Ix) / Iy;
    A56 = 1;
    A62 = (theta_dot / 2) * (Ix - Iy) / Iz;
    A64 = (phi_dot / 2) * (Ix - Iy) / Iz;

    %% ===== Ma trận động học liên tục =====
    A = [ 0   A12   0    0     0   0;
          0    0    0   A24    0   A26;
          0    0    0   A34    0   0;
          0   A42   0    0     0   A46;
          0    0    0    0     0   A56;
          0   A62   0   A64    0   0 ];

    %% ===== Ma trận đầu vào liên tục =====
    B = [ 0        0       0;
          1/Ix     0       0;
          0        0       0;
          0       1/Iy     0;
          0        0       0;
          0        0     1/Iz ];

    %% ===== Ma trận đầu ra =====
    % Đầu ra: [phi; theta; psi]
    C = [ 1 0 0 0 0 0;
          0 0 1 0 0 0;
          0 0 0 0 1 0 ];

    D = zeros(3); % Ma trận feedthrough (không có)

    %% ===== Rời rạc hóa hệ thống bằng phương pháp Euler tiến =====
    Ad = eye(length(A(1,:))) + Ts*A; % Ma trận trạng thái rời rạc
    Bd = Ts * B;                     % Ma trận đầu vào rời rạc
    Cd = C;                          % Ma trận đầu ra giữ nguyên
    Dd = D;                          % Ma trận feedthrough giữ nguyên

end
