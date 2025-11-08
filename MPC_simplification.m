function [Hdb, Fdbt, Cdb, Adc, C_cm_g, y_max_global, y_min_global] = MPC_simplification(Ad, Bd, Cd, Dd, hz, y_max, y_min)
    
    % db  = double bar  (ký hiệu ma trận mở rộng nhiều bước dự đoán)
    % dbt = double bar transpose (phiên bản chuyển vị)
    % dc  = double circumflex (ký hiệu ma trận mở rộng dạng mũ cho A)

    %% ===== Tạo hệ thống mở rộng (Augmented system) =====
    % A_aug: Ma trận trạng thái mở rộng cho MPC (bao gồm trạng thái và đầu vào trước đó)
    A_aug = [Ad, Bd;
             zeros(length(Bd(1,:)), length(Ad(1,:))), eye(length(Bd(1,:)))];

    % B_aug: Ma trận đầu vào mở rộng
    B_aug = [Bd;
             eye(length(Bd(1,:)))];

    % C_aug: Ma trận đầu ra mở rộng (ghép thêm cột 0 để khớp kích thước)
    C_aug = [Cd, zeros(length(Cd(:,1)), length(Bd(1,:)))];

    % D_aug: Ma trận feedthrough (ở đây không dùng vì D = 0)
    D_aug = Dd;

    %% ===== Lấy các trọng số từ hằng số hệ thống =====
    constants = initial_constants();
    Q = constants('Q'); % Trọng số cho đầu ra
    S = constants('S'); % Trọng số cho đầu ra tại thời điểm cuối horizon
    R = constants('R'); % Trọng số cho tín hiệu điều khiển

    %% ===== Ràng buộc =====
    C_cm = constants('C_cm'); % Ma trận chọn đầu ra áp dụng ràng buộc
    C_cm_size = size(C_cm);

    % Ma trận ràng buộc mở rộng cho toàn bộ horizon
    C_cm_g = zeros(C_cm_size(1) * hz, C_cm_size(2) * hz);

    % Vector giá trị max/min mở rộng cho toàn bộ horizon
    y_max_global = zeros(length(y_max) * hz, 1);
    y_min_global = zeros(length(y_min) * hz, 1);

    %% ===== Tiền xử lý ma trận Q, S, R cho MPC =====
    CQC = C_aug' * Q * C_aug; % Q cho các bước giữa horizon
    CSC = C_aug' * S * C_aug; % Q cho bước cuối horizon
    QC  = Q * C_aug;          % Q nhân C cho vector mục tiêu
    SC  = S * C_aug;          % S nhân C cho bước cuối

    % Khởi tạo các ma trận mở rộng cho horizon
    Qdb = zeros(length(CQC(:,1)) * hz, length(CQC(1,:)) * hz);
    Tdb = zeros(length(QC(:,1))  * hz, length(QC(1,:))  * hz);
    Rdb = zeros(length(R(:,1))   * hz, length(R(1,:))   * hz);
    Cdb = zeros(length(B_aug(:,1)) * hz, length(B_aug(1,:)) * hz);
    Adc = zeros(length(A_aug(:,1)) * hz, length(A_aug(1,:)));

    %% ===== Vòng lặp xây dựng các ma trận mở rộng =====
    for i = 1 : hz
        
        if i == hz
            % Bước cuối horizon: dùng S thay cho Q
            Qdb(1+length(CSC(:,1))*(i-1):length(CSC(:,1))*i, ...
                1+length(CSC(1,:))*(i-1):length(CSC(1,:))*i) = CSC;
            Tdb(1+length(SC(:,1))*(i-1):length(SC(:,1))*i, ...
                1+length(SC(1,:))*(i-1):length(SC(1,:))*i) = SC;

            % Ràng buộc
            C_cm_g(C_cm_size(1)*(i-1)+1:C_cm_size(1)*i, ...
                   C_cm_size(2)*(i-1)+1:C_cm_size(2)*i) = C_cm;
        else
            % Các bước giữa horizon: dùng Q thông thường
            Qdb(1+length(CQC(:,1))*(i-1):length(CQC(:,1))*i, ...
                1+length(CQC(1,:))*(i-1):length(CQC(1,:))*i) = CQC;
            Tdb(1+length(QC(:,1))*(i-1):length(QC(:,1))*i, ...
                1+length(QC(1,:))*(i-1):length(QC(1,:))*i) = QC;

            % Ràng buộc
            C_cm_g(C_cm_size(1)*(i-1)+1:C_cm_size(1)*i, ...
                   C_cm_size(2)*(i-1)+1:C_cm_size(2)*i) = C_cm;
        end
        
        % R mở rộng cho toàn bộ horizon
        Rdb(1+length(R(:,1))*(i-1):length(R(:,1))*i, ...
            1+length(R(1,:))*(i-1):length(R(1,:))*i) = R;
        
        % Xây dựng ma trận Cdb (chuỗi tác động của đầu vào qua hệ thống)
        for j = 1 : hz
            if j <= i
                Cdb(1+length(B_aug(:,1))*(i-1):length(B_aug(:,1))*i, ...
                    1+length(B_aug(1,:))*(j-1):length(B_aug(1,:))*j) = A_aug^(i-j) * B_aug;
            end
        end

        % Xây dựng ma trận Adc (dự đoán trạng thái sau i bước)
        Adc(1+length(A_aug(:,1))*(i-1):length(A_aug(:,1))*i, ...
            1:length(A_aug(1,:))) = A_aug^(i);
        
        % Ràng buộc giá trị max/min cho mỗi bước trong horizon
        y_max_global(length(y_max)*(i-1)+1:length(y_max)*i) = y_max;
        y_min_global(length(y_min)*(i-1)+1:length(y_min)*i) = y_min;
    end

    %% ===== Tạo ma trận hàm mục tiêu của MPC =====
    % Hdb: Ma trận Hessian của hàm mục tiêu (dùng trong quadprog)
    Hdb = Cdb' * Qdb * Cdb + Rdb;

    % Fdbt: Ma trận gradient của hàm mục tiêu (phụ thuộc trạng thái hiện tại và tham chiếu)
    Fdbt = [Adc' * Qdb * Cdb; -Tdb * Cdb];
end
