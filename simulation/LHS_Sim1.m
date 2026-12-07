% تنظیمات اولیه
d = 4;
lb = [0, -1, 2 , 0.01];
ub = [1, 1, 5 , 1];
n_init = 10;
N_iter = 30;

% 1. نمونه‌برداری اولیه با LHS
lhs_samples = lhsdesign(n_init, d);
P_all = repmat(lb, n_init, 1) + repmat(ub - lb, n_init, 1) .* lhs_samples;

% 2. اجرای شبیه‌سازی اولیه
V_all = zeros(n_init, 1);
for i = 1:n_init
    V_all(i) = run_simulation(P_all(i, :));
end

% حلقه بهینه‌سازی بیزی
for iter = 1:N_iter
    % 3. آموزش مدل GP
    gprMdl = fitrgp(P_all, V_all, 'KernelFunction', 'ardsquaredexponential');

    % 4. تعریف تابع EI (Expected Improvement)
    fmin = min(V_all);

    EI = @(P) -expected_improvement(P, gprMdl, fmin);  % منفی چون fmincon کمینه می‌کند

    % 5. بهینه‌سازی EI برای یافتن نقطه‌ی بعدی
    best_ei = Inf;
    best_p = [];

    for k = 1:5  % چند شروع تصادفی
        p0 = lb + rand(1,d).*(ub - lb);
        [p_opt, ei_val] = fmincon(EI, p0, [], [], [], [], lb, ub);
        if ei_val < best_ei
            best_ei = ei_val;
            best_p = p_opt;
        end
    end

    % 6. اجرای شبیه‌سازی روی نقطه بهینه EI
    V_new = run_simulation(best_p);

    % 7. افزودن به داده‌ها
    P_all(end+1, :) = best_p;
    V_all(end+1, 1) = V_new;

    % نمایش پیشرفت
    fprintf('Iter %d: V_new = %.6f, Best V = %.6f\n', iter, V_new, min(V_all));
end

% نمایش بهترین مقدار
[best_V, idx] = min(V_all);
best_P = P_all(idx, :);
fprintf('\nبهترین پارامترها:\n');
disp(best_P);
fprintf('کمترین مقدار V: %.6f\n', best_V);
