% Plot two cubic polynomials over x = -0.15 to 0.15

x = abs(linspace(-0.15, 0.15, 500));
x1 = linspace(-0.15, 0.15, 500);

y1 = -40.74*x.^3 + 9.666*x.^2 + 0.77;
y2 = 39.543*x.^3 - 3.685*x.^2 + 0.636*x + 0.7;

figure;
plot(x1, y1, 'b-', 'LineWidth', 1.5); hold on;
plot(x1, y2, 'r--', 'LineWidth', 1.5);
grid on;

xlabel('x');
ylabel('y');
title('Cubic Polynomial Comparison');
legend('y = -40.74x^3 + 9.666x^2 + 0.77', ...
       'y = 39.543x^3 - 3.685x^2 + 0.636x + 0.7', ...
       'Location', 'best');
xlim([-0.15 0.15]);


%% Export points for SolidWorks
N = 100;  % 100 points is plenty; 500 makes SolidWorks sluggish
xs = linspace(-0.15, 0.15, N);
xa = abs(xs);

y1s = -40.74*xa.^3 + 9.666*xa.^2 + 0.77;
y2s = 39.543*xa.^3 - 3.685*xa.^2 + 0.636*xa + 0.7;

z = zeros(N,1);  % planar curve, Z = 0

% Write .sldcrv files (tab-delimited X Y Z)
writematrix([xs(:) y1s(:) z], 'curve1.sldcrv', 'FileType','text', 'Delimiter','tab');
writematrix([xs(:) y2s(:) z], 'curve2.sldcrv', 'FileType','text', 'Delimiter','tab');

