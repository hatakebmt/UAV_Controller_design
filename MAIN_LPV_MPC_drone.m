%% 
clear all       % Xóa tất cả biến trong workspace
close all       % Đóng tất cả các cửa sổ figure
clc             % Xóa màn hình lệnh
echo off        % Tắt hiển thị lệnh
warning off     % Tắt hiển thị cảnh báo

%% ===== Chương trình chính điều khiển drone =====


% Người tạo : Vũ Tiến Đạt-k21-HCMUT-PFIEV-Mechatronics system 
% youtube: https://www.youtube.com/@atvu5238/videos
% Ngày tạo: 19/10/2025

% !!!!!!!!!!!!!!!!!!!!! Chú ý !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
% trong một số trường hợp mô phỏng Matlab đang trong quá trình mô phỏng
% Solver có thể báo lỗi do một số đầu vào là số âm hoặc một số phức. Có thể
% Solver sẽ báo lỗi. Khi đó chỉ cần chạy lại chương trình là được 



% Bộ điều khiển gồm 2 tầng:
% 1. Bộ điều khiển vị trí (Position Controller) sử dụng tuyến tính hóa hồi tiếp trạng thái 
% feedback linearization control ( Tên đầy đủ của nó)
%    → Vòng điều khiển ngoài (Outer loop)
% 2. Bộ điều khiển góc (Attitude Controller) sử dụng LPV-MPC
%    → Vòng điều khiển trong (Inner loop) với động học nhanh hơn

% Các file hàm liên quan đến chương trình này:
%   - initial_constants.m
%   - LPV_cont_discrete.m
%   - MPC_simplification.m
%   - nonlinear_drone_model.m
%   - trajectory_generator.m
%   - pos_controller.m

%% ===== Tải các hằng số hệ thống =====
constants = initial_constants();                  % Lấy cấu hình hằng số
Ts = constants('Ts');                             % Chu kỳ lấy mẫu [s]
controlled_states = constants('controlled_states');  % Số trạng thái được điều khiển
innerDyn_length = constants('innerDyn_length');      % Số vòng lặp trong vòng điều khiển bên trong

%% ===== Sinh tín hiệu quỹ đạo tham chiếu (RRT + Climb/Cruise/Descent) =====
t = 0 : Ts*innerDyn_length : 100;   % thời gian cho vòng ngoài
t_angles = (0:Ts:t(end))';   % thời gian cho inner loop khi vẽ góc


% Cấu hình start/goal
start_xy = [-4, -4];    % điểm đầu 2D
goal_xy  = [ 4,  4];    % điểm đích 2D
height_i = 0.5;         % cao độ lúc bắt đầu
height_f = 0.5;         % cao độ lúc kết thúc (hạ cánh)


%% ===== Sinh chướng ngại vật NGẪU NHIÊN (phức tạp) =====
% Khung không gian 2D (x,y) – có thể thu/phóng để “phức tạp” hơn
bnd = [-6 6 -6 6];                    % [xmin xmax ymin ymax]
Nobs = randi([8 14]);                 % số obstacle ngẫu nhiên 8–14
rMin = 0.5; rMax = 1.3;               % bán kính ngẫu nhiên
safeSG = 0.9;                         % cách start/goal ít nhất

rng('shuffle');                       % random mỗi lần RUN
RADARS_OVERRIDE = sampleRandomRadars( ...
    Nobs, bnd, rMin, rMax, start_xy, goal_xy, safeSG);

% Tăng độ “phức tạp”: thêm 1–2 cụm chùm (cluster) nhỏ gần nhau
if rand < 0.8
    nCl = randi([1 2]);
    for k = 1:nCl
        c0  = [ (bnd(1)+bnd(2))/2 + (rand-0.5)*4 , ...
                (bnd(3)+bnd(4))/2 + (rand-0.5)*4 ];
        for j = 1:randi([3 5])
            rr = rMin + rand*(rMax-rMin)*0.7;
            off = 0.6 + 1.2*rand;
            ang = 2*pi*rand;
            RADARS_OVERRIDE(end+1,:) = [c0 + off*[cos(ang) sin(ang)], rr];
        end
    end
end

% truyền vào generator qua Base (trajectory_generator sẽ tự lấy nếu có)
assignin('base','RADARS_OVERRIDE',RADARS_OVERRIDE);

% (Tùy chọn) vẽ nhanh bản đồ 2D để xem trước
%{
figure('Name','Random Obstacles Preview'); hold on; axis equal; grid on;
xlabel('x [m]'); ylabel('y [m]'); xlim(bnd(1:2)); ylim(bnd(3:4));
plot(start_xy(1),start_xy(2),'g*'); plot(goal_xy(1),goal_xy(2),'m*');
for i=1:size(RADARS_OVERRIDE,1)
    th = linspace(0,2*pi,128);
    fill(RADARS_OVERRIDE(i,1)+RADARS_OVERRIDE(i,3)*cos(th), ...
         RADARS_OVERRIDE(i,2)+RADARS_OVERRIDE(i,3)*sin(th), ...
         [1 0 0],'FaceAlpha',0.15,'EdgeColor',[1 0 0]);
end
%}



% Gọi generator (bên trong tự lấy radar từ initial_constants)
[X_ref, X_dot_ref, X_dot_dot_ref, ...
 Y_ref, Y_dot_ref, Y_dot_dot_ref, ...
 Z_ref, Z_dot_ref, Z_dot_dot_ref, ...
 psi_ref] = trajectory_generator(t, start_xy, goal_xy, height_i, height_f);

plotl = length(t);


%% ===== Trạng thái ban đầu của drone =====

% Vận tốc tịnh tiến ban đầu
ut = 0; 
vt = 0;
wt = 0;

% Vận tốc quay ban đầu
pt = 0;
qt = 0;
rt = 0;

% Vị trí ban đầu (X, Y, Z)
xt = 0;      % X ban đầu
yt = -1;     % Y ban đầu
zt = 0;      % Z ban đầu

% Góc Euler ban đầu (roll, pitch, yaw)
phit    = 0;                     % Roll ban đầu
thetat  = 0;                     % Pitch ban đầu
psit    = psi_ref(1,2);          % Yaw ban đầu (lấy từ quỹ đạo tham chiếu)

% Gộp thành vector trạng thái
states = [ut, vt, wt, pt, qt, rt, xt, yt, zt, phit, thetat, psit];
states_total = states; % Lưu lịch sử trạng thái

% Góc tham chiếu ban đầu bằng góc hiện tại
ref_angles_total = [phit, thetat, psit];

% Vận tốc XYZ tham chiếu ban đầu
velocityXYZ_total = [X_dot_ref(1,2), Y_dot_ref(1,2), Z_dot_ref(1,2)];

%% ===== Cấu hình trạng thái ban đầu của động cơ =====
omega1 = 110*pi/3; % [rad/s] tại t = -1 s
omega2 = 110*pi/3; 
omega3 = 110*pi/3; 
omega4 = 110*pi/3; 

% Lấy các hằng số khí động
ct = constants('ct'); % Hệ số lực nâng
cq = constants('cq'); % Hệ số mô-men xoắn
l  = constants('l');  % Cánh tay đòn từ tâm đến động cơ

% Tính các tín hiệu điều khiển ban đầu (U1, U2, U3, U4)
U1 = ct * (omega1^2 + omega2^2 + omega3^2 + omega4^2);          % Lực nâng tổng
U2 = ct * l * (omega2^2 - omega4^2);                            % Mô-men quanh trục X
U3 = ct * l * (omega3^2 - omega1^2);                            % Mô-men quanh trục Y
U4 = cq * (-omega1^2 + omega2^2 - omega3^2 + omega4^2);         % Mô-men quanh trục Z

UTotal = [U1, U2, U3, U4]; % Vector đầu vào

% Biến toàn cục lưu tổng tốc độ quay có trọng số
global omega_total
omega_total = omega1 - omega2 + omega3 - omega4;

%% ===== Ràng buộc đầu vào điều khiển =====
omega_min = constants('omega_min'); % Giới hạn dưới tốc độ quay
omega_max = constants('omega_max'); % Giới hạn trên tốc độ quay

% Giới hạn cho U1 (lực nâng tổng)
U1_min = ct * 4 * omega_min.^2;
U1_max = ct * 4 * omega_max.^2;

% Giới hạn cho U2 (mô-men quanh trục X)
U2_min = ct * l * (omega_min.^2 - omega_max.^2);
U2_max = ct * l * (omega_max.^2 - omega_min.^2);

% Giới hạn cho U3 (mô-men quanh trục Y)
U3_min = ct * l * (omega_min.^2 - omega_max.^2);
U3_max = ct * l * (omega_max.^2 - omega_min.^2);

% Giới hạn cho U4 (mô-men quanh trục Z)
U4_min = cq * (-2*omega_max.^2 + 2*omega_min.^2);
U4_max = cq * (-2*omega_min.^2 + 2*omega_max.^2);

% Vector giá trị cực đại / cực tiểu cho U2, U3, U4
y_max = [U2_max; U3_max; U4_max];
y_min = [U2_min; U3_min; U4_min];



%% ===== ANIMATION setup (đặt trước vòng for i_global) =====
% Giới hạn khung vẽ theo bounds hoặc tự suy ra
if isKey(constants,'bounds')
    bnd = constants('bounds');  % [xmin xmax ymin ymax]
else
    bnd = [min(X_ref(:,2))-1, max(X_ref(:,2))+1, ...
           min(Y_ref(:,2))-1, max(Y_ref(:,2))+1];
end
zmax_vis = max([Z_ref(:,2); 0]) + 1;

fig_anim = figure('Name','UAV Animation','Color','w');
ax_anim  = axes(fig_anim); hold(ax_anim,'on'); grid(ax_anim,'on'); axis(ax_anim,'equal');
xlabel(ax_anim,'x [m]'); ylabel(ax_anim,'y [m]'); zlabel(ax_anim,'z [m]');
xlim(ax_anim, bnd(1:2)); ylim(ax_anim, bnd(3:4)); zlim(ax_anim, [0 zmax_vis]);
view(ax_anim, 35, 25);

% Vẽ quỹ đạo tham chiếu (màu xanh đứt)
hRef = plot3(ax_anim, X_ref(:,2), Y_ref(:,2), Z_ref(:,2), '--b', 'LineWidth', 1.5);

% Vẽ vật cản (đĩa tròn tại z = H_cruise hoặc z = 0..H)
Hcr = isKey(constants,'H_cruise') * constants('H_cruise');  % 0 nếu không có
radars_plan = [];
if evalin('base','exist(''RRT_TREE'',''var'')')
    radars_plan = evalin('base','RRT_TREE.radars');
elseif isKey(constants,'radars')
    radars_plan = constants('radars');
end
for iObs = 1:size(radars_plan,1)
    th = linspace(0,2*pi,120);
    xx = radars_plan(iObs,1) + radars_plan(iObs,3)*cos(th);
    yy = radars_plan(iObs,2) + radars_plan(iObs,3)*sin(th);
    if Hcr > 0
        % “đĩa” ở z = Hcr
        fill3(ax_anim, xx, yy, Hcr*ones(size(xx)), [1 0 0], ...
              'FaceAlpha',0.15,'EdgeColor',[1 0 0]);
    else
        % “đĩa” ở z = 0
        fill3(ax_anim, xx, yy, zeros(size(xx)), [1 0 0], ...
              'FaceAlpha',0.15,'EdgeColor',[1 0 0]);
    end
end

% Tạo vết bay thực tế (màu đỏ)
hTrail = animatedline(ax_anim, 'Color',[0.85 0.1 0.1], 'LineWidth',1.5);

% Tạo mô hình UAV (dấu X 4 cánh) – trả về các handle để cập nhật nhanh
scale_uav = 0.25;  % kích thước mô hình
hUAV = makeUAV(ax_anim, scale_uav);  % (hàm ở cuối file)


%% ===== Bắt đầu vòng điều khiển chính =====
for i_global = 1 : plotl-1
    
    %% --- Bộ điều khiển vị trí (State Feedback Linearization) ---
    [phi_ref, theta_ref, U1] = pos_controller( ...
        X_ref(i_global+1,2), X_dot_ref(i_global+1,2), X_dot_dot_ref(i_global+1,2), ...
        Y_ref(i_global+1,2), Y_dot_ref(i_global+1,2), Y_dot_dot_ref(i_global+1,2), ...
        Z_ref(i_global+1,2), Z_dot_ref(i_global+1,2), Z_dot_dot_ref(i_global+1,2), ...
        psi_ref(i_global+1,2), states);

        %% === CBF-QP FILTER (an toàn XY) ===
    % Chuyển (phi_ref, theta_ref) -> gia tốc mong muốn trong WORLD (x,y)
    g       = constants('g');
    psi_now = states(12);                       % yaw hiện tại
    cpsi = cos(psi_now);  spsi = sin(psi_now);
    Rz   = [cpsi -spsi; spsi cpsi];            % quay body->world (mặt phẳng)

    a_body_des = [ g*theta_ref; -g*phi_ref ];  % ax ≈ g*theta, ay ≈ -g*phi (small-angle)
    a_des      = Rz * a_body_des;              % -> world

    % Lấy vận tốc XY hiện tại (world). Bạn đã lưu trong velocityXYZ_total:
    vx = velocityXYZ_total(end,1);
    vy = velocityXYZ_total(end,2);
    p_xy = states(7:8).';                      % [x y] world
    v_xy = [vx; vy];

    % Lấy danh sách obstacles dùng khi plan (nếu có RRT_TREE thì lấy ở đó)
    if evalin('base','exist(''RRT_TREE'',''var'')')
        radars_plan = evalin('base','RRT_TREE.radars');
    else
        radars_plan = constants('radars');     % có thể rỗng []
    end

    % Tham số CBF
    parsCBF.w     = 2.0;       % omega (độ “cứng” của rào)
    parsCBF.zeta  = 0.7;       % damping
    parsCBF.h_act = 1.0;       % chỉ kích hoạt khi cách mép < 1 m
    parsCBF.a_max = 5.0;       % giới hạn |ax|,|ay| [m/s^2]
    parsCBF.Q     = eye(2);    % trọng số gần với a_des
    parsCBF.rho   = 1e4;       % phạt slack (càng lớn càng “cứng”)

    % Gọi bộ lọc CBF (QP rất nhỏ)
    a_safe = cbf_filter(a_des, p_xy(:), v_xy(:), radars_plan, parsCBF);

    % Đổi lại thành (phi_ref, theta_ref) để gửi xuống inner loop
    a_body_safe = Rz.' * a_safe;               % world -> body-horizontal
    theta_ref   = a_body_safe(1) / g;
    phi_ref     = -a_body_safe(2) / g;

    
    % Tạo vector góc roll và pitch tham chiếu cho inner loop
    Phi_ref   = phi_ref   * ones(innerDyn_length+1, 1);
    Theta_ref = theta_ref * ones(innerDyn_length+1, 1);
    
    %% --- Kiểm tra ràng buộc U1 ---
    if U1 < U1_min
        U1 = U1_min;
    end
    if U1 > U1_max
        U1 = U1_max;
    end
    
    %% --- Sinh giá trị yaw tham chiếu tăng tuyến tính ---
    Psi_ref = zeros(innerDyn_length+1, 1);
    for yaw_step = 1 : (innerDyn_length+1)
        Psi_ref(yaw_step) = psi_ref(i_global, 2) + ...
            (psi_ref(i_global+1, 2) - psi_ref(i_global, 2)) / (Ts * innerDyn_length) ...
            * Ts * (yaw_step - 1);
    end
    
    % Lưu toàn bộ góc tham chiếu vào mảng
    ref_angles_total = [ref_angles_total; Phi_ref(2:end), Theta_ref(2:end), Psi_ref(2:end)];

   %% ===== Tạo vector tham chiếu =====
refSignals = zeros(length(Phi_ref(:,1)) * controlled_states, 1);
% Định dạng vector refSignals:
%   [Phi_ref; Theta_ref; Psi_ref; Phi_ref; ...] lặp theo tần số vòng lặp inner loop
%   cho mỗi bộ giá trị đầu ra từ bộ điều khiển vị trí (outer loop)

k_ref_local = 1; % Biến đếm vị trí góc tham chiếu
for i = 1 : controlled_states : length(refSignals)
    refSignals(i)   = Phi_ref(k_ref_local, 1);   % Góc roll tham chiếu
    refSignals(i+1) = Theta_ref(k_ref_local, 1); % Góc pitch tham chiếu
    refSignals(i+2) = Psi_ref(k_ref_local, 1);   % Góc yaw tham chiếu
    k_ref_local = k_ref_local + 1;
end

k_ref_local = 1;            % Đặt lại biến đếm để đọc góc tham chiếu
hz = constants('hz');       % Horizon length (số bước dự đoán trong MPC)

for i = 1 : innerDyn_length
    %% ===== Sinh các ma trận rời rạc LPV: Ad, Bd, Cd, Dd =====
    [Ad, Bd, Cd, Dd, x_dot, y_dot, z_dot, ...
     phit, phi_dot, thetat, theta_dot, psit, psi_dot] = LPV_cont_discrete(states);

    % Lưu vận tốc XYZ vào lịch sử
    velocityXYZ_total = [velocityXYZ_total; [x_dot, y_dot, z_dot]];

    %% ===== Sinh vector trạng thái hiện tại và vector tham chiếu =====
    % Trạng thái mở rộng (augmented state)
    x_aug_t = [phit; phi_dot; thetat; theta_dot; psit; psi_dot; U2; U3; U4];

    % Tăng vị trí đọc tham chiếu
    k_ref_local = k_ref_local + controlled_states;

    % Lấy giá trị tham chiếu cho horizon
    if k_ref_local + controlled_states*hz - 1 <= length(refSignals)
        r = refSignals(k_ref_local : k_ref_local + controlled_states*hz - 1);
    else
        r = refSignals(k_ref_local : length(refSignals));
        hz = hz - 1; % Nếu hết dữ liệu tham chiếu thì giảm horizon
    end

    %% ===== Sinh các ma trận đơn giản hóa cho hàm chi phí MPC =====
    [Hdb, Fdbt, Cdb, Adc, C_cm_g, y_max_global, y_min_global] = ...
        MPC_simplification(Ad, Bd, Cd, Dd, hz, y_max, y_min);

    % Hàm mục tiêu của quadprog: min(du) 1/2*du'Hdb*du + f'du
    ft = [x_aug_t', r'] * Fdbt;

    %% ===== Thiết lập ràng buộc =====
    CC  = C_cm_g * Cdb;
    G   = [CC; -CC]; % Ma trận bất đẳng thức G*du <= h
    CAX = C_cm_g * Adc * x_aug_t;
    h1  = y_max_global - CAX;
    h2  = -y_min_global + CAX;
    ht  = [h1; h2]'; % Vector ràng buộc

    %% ===== Gọi bộ giải tối ưu quadprog =====

    % Kiểm tra Hdb có xác định dương không (để bài toán có nghiệm tối ưu hữu hạn)
    [~, p] = chol(Hdb);
    if p ~= 0
        disp('Hdb KHÔNG xác định dương');
    end

    % Cài đặt tùy chọn cho quadprog
    options = optimoptions('quadprog', 'Display', 'off', 'LinearSolver', 'dense');

    % Giải bài toán tối ưu
    [du, fval] = quadprog(Hdb, ft, G, ht, [], [], [], [], [], options);

    %% ===== Cập nhật giá trị điều khiển =====
    U2 = U2 + du(1);
    U3 = U3 + du(2);
    U4 = U4 + du(3);

    % Lưu lại lịch sử điều khiển
    UTotal = [UTotal; U1, U2, U3, U4];

    %% ===== Tính lại tốc độ quay động cơ từ U1, U2, U3, U4 =====
    U1C = U1 / ct;
    U2C = U2 / (ct * l);
    U3C = U3 / (ct * l);
    U4C = U4 / cq;

    omega_Matrix = [ 1  1  1  1;
                     0  1  0 -1;
                    -1  0  1  0;
                    -1  1 -1  1];

    UC_vector    = [U1C; U2C; U3C; U4C];
    omegas_vector = inv(omega_Matrix) * UC_vector;

    omega1 = sqrt(omegas_vector(1));
    omega2 = sqrt(omegas_vector(2));
    omega3 = sqrt(omegas_vector(3));
    omega4 = sqrt(omegas_vector(4));

    % Tính lại omega_total
    omega_total = omega1 - omega2 + omega3 - omega4;

    %% ===== Mô phỏng trạng thái mới bằng mô hình phi tuyến =====
    T = (Ts) * (i-1) : (Ts)/30 : Ts*(i-1) + (Ts);
    [T, x] = ode45(@(t, x) nonlinear_drone_model(t, x, [U1, U2, U3, U4]), T, states);

    % Lấy trạng thái cuối cùng làm trạng thái hiện tại
    states = x(end, :);
    states_total = [states_total; states];

        % ===== CẬP NHẬT ANIMATION (dán ngay sau khi cập nhật states) =====
    pos_now = states(7:9);              % [x y z]
    eul_now = states(10:12);            % [phi theta psi]

    % cập nhật mô hình UAV (thân xoay theo roll-pitch-yaw)
    updateUAV(hUAV, pos_now, eul_now);  % (hàm ở cuối file)

    % thêm điểm vào vết bay
    addpoints(hTrail, pos_now(1), pos_now(2), pos_now(3));

    drawnow limitrate;                  % vẽ mượt, không tốn CPU


    % Kiểm tra có phần ảo trong trạng thái không (lỗi mô phỏng)
    imaginary_check = imag(states) ~= 0;
    imaginary_check_sum = sum(imaginary_check);
    if imaginary_check_sum ~= 0
        disp('Tồn tại phần ảo trong trạng thái - Có lỗi xảy ra');
    end
end
end

%% ===== Vẽ quỹ đạo bay =====
figure;
plot3(X_ref(:,2), Y_ref(:,2), Z_ref(:,2), '--b', 'LineWidth', 2) % Quỹ đạo tham chiếu
hold on
plot3(states_total(1:innerDyn_length:end, 7), ...
      states_total(1:innerDyn_length:end, 8), ...
      states_total(1:innerDyn_length:end, 9), 'r', 'LineWidth', 1) % Quỹ đạo thực tế
grid on;
xlabel('x-position [m]', 'FontSize', 15)
ylabel('y-position [m]', 'FontSize', 15)
zlabel('z-position [m]', 'FontSize', 15)
legend({'position-ref', 'position'}, 'Location', 'northeast', 'FontSize', 15)

%% ===== Vẽ từng trục vị trí & vận tốc =====

% --- X và X_dot ---
figure;
subplot(2,1,1)
plot(t(1:plotl), X_ref(1:plotl,2), '--b', 'LineWidth', 2)
hold on
plot(t(1:plotl), states_total(1:innerDyn_length:end,7), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('x-position [m]', 'FontSize', 15)
legend({'x-ref', 'x-position'}, 'Location', 'northeast', 'FontSize', 15)

subplot(2,1,2)
plot(t(1:plotl), X_dot_ref(1:plotl,2), '--b', 'LineWidth', 2)
hold on
plot(t(1:plotl), velocityXYZ_total(1:innerDyn_length:end,1), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('x-velocity [m/s]', 'FontSize', 15)
legend({'x-dot-ref', 'x-velocity'}, 'Location', 'northeast', 'FontSize', 15)

% --- Y và Y_dot ---
figure;
subplot(2,1,1)
plot(t(1:plotl), Y_ref(1:plotl,2), '--b', 'LineWidth', 2)
hold on
plot(t(1:plotl), states_total(1:innerDyn_length:end,8), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('y-position [m]', 'FontSize', 15)
legend({'y-ref', 'y-position'}, 'Location', 'northeast', 'FontSize', 15)

subplot(2,1,2)
plot(t(1:plotl), Y_dot_ref(1:plotl,2), '--b', 'LineWidth', 2)
hold on
plot(t(1:plotl), velocityXYZ_total(1:innerDyn_length:end,2), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('y-velocity [m/s]', 'FontSize', 15)
legend({'y-dot-ref', 'y-velocity'}, 'Location', 'northeast', 'FontSize', 15)

% --- Z và Z_dot ---
figure;
subplot(2,1,1)
plot(t(1:plotl), Z_ref(1:plotl,2), '--b', 'LineWidth', 2)
hold on
plot(t(1:plotl), states_total(1:innerDyn_length:end,9), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('z-position [m]', 'FontSize', 15)
legend({'z-ref', 'z-position'}, 'Location', 'northeast', 'FontSize', 15)

subplot(2,1,2)
plot(t(1:plotl), Z_dot_ref(1:plotl,2), '--b', 'LineWidth', 2)
hold on
plot(t(1:plotl), velocityXYZ_total(1:innerDyn_length:end,3), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('z-velocity [m/s]', 'FontSize', 15)
legend({'z-dot-ref', 'z-velocity'}, 'Location', 'northeast', 'FontSize', 15)


%% ===== Vẽ từng góc (phi, theta, psi) riêng biệt =====

% --- Góc phi (roll) ---
figure;
subplot(3,1,1)
% Vẽ góc phi tham chiếu
plot(t_angles(1:length(ref_angles_total(:,1))), ref_angles_total(:,1), '--b', 'LineWidth', 2)
hold on
% Vẽ góc phi thực tế
plot(t_angles(1:length(states_total(:,10))), states_total(:,10), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('phi-angle [rad]', 'FontSize', 15) % Góc roll tính bằng radian
legend({'phi-ref', 'phi-angle'}, 'Location', 'northeast', 'FontSize', 15)

% --- Góc theta (pitch) ---
subplot(3,1,2)
% Vẽ góc theta tham chiếu
plot(t_angles(1:length(ref_angles_total(:,2))), ref_angles_total(:,2), '--b', 'LineWidth', 2)
hold on
% Vẽ góc theta thực tế
plot(t_angles(1:length(states_total(:,11))), states_total(:,11), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('theta-angle [rad]', 'FontSize', 15) % Góc pitch tính bằng radian
legend({'theta-ref', 'theta-angle'}, 'Location', 'northeast', 'FontSize', 15)

% --- Góc psi (yaw) ---
subplot(3,1,3)
% Vẽ góc psi tham chiếu
plot(t_angles(1:length(ref_angles_total(:,3))), ref_angles_total(:,3), '--b', 'LineWidth', 2)
hold on
% Vẽ góc psi thực tế
plot(t_angles(1:length(states_total(:,12))), states_total(:,12), 'r', 'LineWidth', 1)
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('psi-angle [rad]', 'FontSize', 15) % Góc yaw tính bằng radian
legend({'psi-ref', 'psi-angle'}, 'Location', 'northeast', 'FontSize', 15)


%% ===== Vẽ các đầu vào điều khiển (U1, U2, U3, U4) =====

figure
% --- Lực nâng tổng U1 ---
subplot(4,1,1)
plot(t_angles(1:length(states_total(:,10))), UTotal(:,1))
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('U1 [N]', 'FontSize', 15) % Lực nâng [N]

% --- Mô-men quanh trục X: U2 ---
subplot(4,1,2)
plot(t_angles(1:length(states_total(:,10))), UTotal(:,2))
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('U2 [Nm]', 'FontSize', 15) % Mô-men [N·m]

% --- Mô-men quanh trục Y: U3 ---
subplot(4,1,3)
plot(t_angles(1:length(states_total(:,10))), UTotal(:,3))
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('U3 [Nm]', 'FontSize', 15) % Mô-men [N·m]

% --- Mô-men quanh trục Z: U4 ---
subplot(4,1,4)
plot(t_angles(1:length(states_total(:,10))), UTotal(:,4))
grid on
xlabel('time [s]', 'FontSize', 15)
ylabel('U4 [Nm]', 'FontSize', 15) % Mô-men [N·m]


