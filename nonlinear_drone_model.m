function dx = nonlinear_drone_model(t, states, U)
    % ===== Mô hình động lực học phi tuyến của drone =====
    % Trong mô phỏng này, sử dụng hệ tọa độ gắn liền với thân (body frame)
    % và ma trận biến đổi từ body frame sang inertial frame
    % Thay vì dùng hệ quy chiếu hỗn hợp (hybrid frame).
    % Lý do: ode45 yêu cầu hệ phương trình phi tuyến ở dạng phương trình vi phân bậc 1.

    %% ===== Các hằng số của hệ thống =====
    constants = initial_constants();
    Ix  = constants('Ix');  % Mô men quán tính quanh trục X [kg·m^2]
    Iy  = constants('Iy');  % Mô men quán tính quanh trục Y [kg·m^2]
    Iz  = constants('Iz');  % Mô men quán tính quanh trục Z [kg·m^2]
    m   = constants('m');   % Khối lượng drone [kg]
    g   = constants('g');   % Gia tốc trọng trường [m/s^2]
    Jtp = constants('Jtp'); % Mô men quán tính của cánh quạt [N·m·s^2 = kg·m^2]
    
    %% ===== Vector trạng thái =====
    % states = [u, v, w, p, q, r, x, y, z, phi, theta, psi]
    % u, v, w    : Vận tốc tịnh tiến trong body frame [m/s]
    % p, q, r    : Tốc độ quay quanh các trục body frame [rad/s]
    % x, y, z    : Vị trí trong hệ quy chiếu quán tính [m]
    % phi        : Góc roll [rad]
    % theta      : Góc pitch [rad]
    % psi        : Góc yaw [rad]
    u     = states(1);
    v     = states(2);
    w     = states(3);
    p     = states(4);
    q     = states(5);
    r     = states(6);
    x     = states(7);
    y     = states(8);
    z     = states(9);
    phi   = states(10);
    theta = states(11);
    psi   = states(12);
    
    %% ===== Vector đầu vào điều khiển =====
    % U1: Lực nâng tổng [N]
    % U2: Mô-men quanh trục X [N·m]
    % U3: Mô-men quanh trục Y [N·m]
    % U4: Mô-men quanh trục Z [N·m]
    U1 = U(1);
    U2 = U(2);
    U3 = U(3);
    U4 = U(4);
    
    %% ===== Ma trận quay từ body frame sang inertial frame =====
    % Dùng để chuyển [u; v; w] sang [x_dot; y_dot; z_dot] trong quán tính
    R_matrix = [ cos(theta)*cos(psi),  sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi),  cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
                 cos(theta)*sin(psi),  sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi),  cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
                -sin(theta),           sin(phi)*cos(theta),                              cos(phi)*cos(theta) ];
    
    %% ===== Ma trận biến đổi từ tốc độ quay p,q,r sang tốc độ thay đổi góc Euler =====
    T_matrix = [ 1,  sin(phi)*tan(theta),   cos(phi)*tan(theta);
                 0,  cos(phi),             -sin(phi);
                 0,  sin(phi)*sec(theta),   cos(phi)*sec(theta) ];
    
    %% ===== Biến toàn cục =====
    global omega_total % Tổng tốc độ quay có tính toán hiệu ứng moment phản lực
    
    %% ===== Phương trình động lực học phi tuyến =====
    % dx(i) là đạo hàm theo thời gian của biến trạng thái thứ i

    dx(1,1)  = (v*r - w*q) + g*sin(theta);                     % u_dot   - Gia tốc theo trục X body
    dx(2,1)  = (w*p - u*r) - g*cos(theta)*sin(phi);            % v_dot   - Gia tốc theo trục Y body
    dx(3,1)  = (u*q - v*p) - g*cos(theta)*cos(phi) + U1/m;     % w_dot   - Gia tốc theo trục Z body
    dx(4,1)  = q*r*(Iy-Iz)/Ix - (Jtp/Ix)*q*omega_total + U2/Ix; % p_dot   - Gia tốc góc quanh trục X
    dx(5,1)  = p*r*(Iz-Ix)/Iy + (Jtp/Iy)*p*omega_total + U3/Iy; % q_dot   - Gia tốc góc quanh trục Y
    dx(6,1)  = p*q*(Ix-Iy)/Iz + U4/Iz;                         % r_dot   - Gia tốc góc quanh trục Z
    dx(7,1)  = R_matrix(1,:) * [u; v; w];                      % x_dot   - Vận tốc trong quán tính trục X
    dx(8,1)  = R_matrix(2,:) * [u; v; w];                      % y_dot   - Vận tốc trong quán tính trục Y
    dx(9,1)  = R_matrix(3,:) * [u; v; w];                      % z_dot   - Vận tốc trong quán tính trục Z
    dx(10,1) = T_matrix(1,:) * [p; q; r];                      % phi_dot     - Tốc độ thay đổi góc roll
    dx(11,1) = T_matrix(2,:) * [p; q; r];                      % theta_dot   - Tốc độ thay đổi góc pitch
    dx(12,1) = T_matrix(3,:) * [p; q; r];                      % psi_dot     - Tốc độ thay đổi góc yaw
end
