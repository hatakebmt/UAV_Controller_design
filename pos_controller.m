function [Phi_ref, Theta_ref, U1] = pos_controller( ...
    X_ref, X_dot_ref, X_dot_dot_ref, ...
    Y_ref, Y_dot_ref, Y_dot_dot_ref, ...
    Z_ref, Z_dot_ref, Z_dot_dot_ref, ...
    Psi_ref, states)

%% ===== Lấy các hằng số hệ thống =====
constants = initial_constants();
m  = constants('m');   % Khối lượng của drone [kg]
g  = constants('g');   % Gia tốc trọng trường [m/s^2]
px = constants('px');  % Cực mong muốn cho điều khiển trục X
py = constants('py');  % Cực mong muốn cho điều khiển trục Y
pz = constants('pz');  % Cực mong muốn cho điều khiển trục Z

%% ===== Lấy giá trị trạng thái hiện tại =====
% Vector trạng thái: [u, v, w, p, q, r, x, y, z, phi, theta, psi]
u     = states(1);   % Vận tốc theo trục X (body frame) [m/s]
v     = states(2);   % Vận tốc theo trục Y (body frame) [m/s]
w     = states(3);   % Vận tốc theo trục Z (body frame) [m/s]
x     = states(7);   % Vị trí X trong hệ quán tính [m]
y     = states(8);   % Vị trí Y trong hệ quán tính [m]
z     = states(9);   % Vị trí Z trong hệ quán tính [m]
phi   = states(10);  % Góc roll [rad]
theta = states(11);  % Góc pitch [rad]
psi   = states(12);  % Góc yaw [rad]

%% ===== Ma trận quay từ vận tốc body sang vận tốc trong quán tính =====
R_matrix = [ cos(theta)*cos(psi),  sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi),  cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
             cos(theta)*sin(psi),  sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi),  cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
            -sin(theta),           sin(phi)*cos(theta),                              cos(phi)*cos(theta) ];

% Vận tốc trong quán tính
x_dot = R_matrix(1,:) * [u; v; w]; % Vận tốc trục X
y_dot = R_matrix(2,:) * [u; v; w]; % Vận tốc trục Y
z_dot = R_matrix(3,:) * [u; v; w]; % Vận tốc trục Z

%% ===== Tính sai số vị trí và vận tốc =====
ex     = X_ref - x;       % Sai số vị trí X
ex_dot = X_dot_ref - x_dot; % Sai số vận tốc X

ey     = Y_ref - y;       % Sai số vị trí Y
ey_dot = Y_dot_ref - y_dot; % Sai số vận tốc Y

ez     = Z_ref - z;       % Sai số vị trí Z
ez_dot = Z_dot_ref - z_dot; % Sai số vận tốc Z

%% ===== Tính hệ số K1, K2 và giá trị ux, uy, uz để ổn định hệ con vị trí =====
% Trục X
kx1 = (px(1) - (px(1) + px(2))/2).^2 - (px(1) + px(2)).^2 / 4;
kx2 = px(1) + px(2);
kx1 = real(kx1);
kx2 = real(kx2);

% Trục Y
ky1 = (py(1) - (py(1) + py(2))/2).^2 - (py(1) + py(2)).^2 / 4;
ky2 = py(1) + py(2);
ky1 = real(ky1);
ky2 = real(ky2);

% Trục Z
kz1 = (pz(1) - (pz(1) + pz(2))/2).^2 - (pz(1) + pz(2)).^2 / 4;
kz2 = pz(1) + pz(2);
kz1 = real(kz1);
kz2 = real(kz2);

% Tín hiệu điều khiển tạm thời cho vị trí (theo mô hình tuyến tính hóa)
ux = kx1 * ex + kx2 * ex_dot;
uy = ky1 * ey + ky2 * ey_dot;
uz = kz1 * ez + kz2 * ez_dot;

%% ===== Tính gia tốc mong muốn vx, vy, vz =====
vx = X_dot_dot_ref - ux;
vy = Y_dot_dot_ref - uy;
vz = Z_dot_dot_ref - uz;

%% ===== Tính góc pitch (Theta_ref) =====
a = vx / (vz + g);
b = vy / (vz + g);
c = cos(Psi_ref);
d = sin(Psi_ref);

tan_theta = a*c + b*d;
Theta_ref = atan(tan_theta);

%% ===== Xử lý singularity cho Psi_ref =====
if Psi_ref >= 0
    Psi_ref_singularity = Psi_ref - floor(abs(Psi_ref) / (2*pi)) * 2*pi;
else
    Psi_ref_singularity = Psi_ref + floor(abs(Psi_ref) / (2*pi)) * 2*pi;
end

%% ===== Tính góc roll (Phi_ref) =====
if or( ...
       or(abs(Psi_ref_singularity) < pi/4, abs(Psi_ref_singularity) > 7*pi/4), ...
       and(abs(Psi_ref_singularity) > 3*pi/4, abs(Psi_ref_singularity) < 5*pi/4) )
    tan_phi = cos(Theta_ref) * (tan(Theta_ref)*d - b) / c;
else
    tan_phi = cos(Theta_ref) * (a - tan(Theta_ref)*c) / d;
end

Phi_ref = atan(tan_phi);

%% ===== Tính lực nâng tổng U1 =====
U1 = (vz + g) * m / (cos(Phi_ref) * cos(Theta_ref));

end
