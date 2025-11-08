function h = makeUAV(ax, s)
% Vẽ UAV dạng chữ X đơn giản: 4 “cánh” + thân
% s: scale
arms = s * [ % mỗi cột là 1 đầu cánh trong body frame
     1  0  0;   -1  0  0;   0  1  0;   0 -1  0
]';
arms = reshape(arms, [3,4]);

% Tạo 4 line cho 4 cánh
h.arm(1) = plot3(ax, [0 0],[0 0],[0 0],'k-','LineWidth',2); % sẽ cập nhật sau
h.arm(2) = plot3(ax, [0 0],[0 0],[0 0],'k-','LineWidth',2);
h.arm(3) = plot3(ax, [0 0],[0 0],[0 0],'k-','LineWidth',2);
h.arm(4) = plot3(ax, [0 0],[0 0],[0 0],'k-','LineWidth',2);

% Thân: chấm tròn/marker
h.body = plot3(ax, 0,0,0,'o','MarkerSize',6,'MarkerFaceColor',[0 0.4 1],'MarkerEdgeColor','none');

% Lưu thêm endpoints trong body (để đỡ tạo lại)
h.arm_body = arms;
end


