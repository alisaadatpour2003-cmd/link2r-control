% Build a Gaussian Process model for V = f(P), where f is expensive to evaluate

% Step 1: Initial Sampling using LHS
% Define the number of parameters and their ranges
d = 4;              % Number of parameters (e.g., 3-dimensional P)
lb = [0, -1, 2 , 0.01];    % Lower bounds for each parameter
ub = [1, 1, 5 , 1];     % Upper bounds for each parameter
n = 10;             % Number of initial samples

% Generate LHS samples in [0,1]^d
lhs_samples = lhsdesign(n, d);

% Scale samples to the specified ranges [lb, ub]
P_init = repmat(lb, n, 1) + repmat(ub - lb, n, 1) .* lhs_samples;

% Step 2: Evaluate the Function f on Initial Samples
% Initialize output array
V_init = zeros(n, 1);

% Assume run_simulation(P) returns V for a parameter vector P
for i = 1:n
    V_init(i) = run_simulation(P_init(i, :));
end

% Step 3: Train a Gaussian Process (GP) Model
% Train GP with ARD Squared Exponential kernel
gprMdl = fitrgp(P_init, V_init, 'KernelFunction', 'ardsquaredexponential');

% The trained model (gprMdl) can predict V for new P with uncertainty:
% [V_pred, V_sd] = predict(gprMdl, P_new);

% Step 4: (Optional) Visualize the GP Predictions
% Visualization is shown only for d=2; adjust d above if needed
if d == 2
    % Create a 50x50 grid over the parameter space
    [P1, P2] = meshgrid(linspace(lb(1), ub(1), 50), linspace(lb(2), ub(2), 50));
    P_grid = [P1(:), P2(:)];

    % Predict mean and standard deviation on the grid
    [V_pred, V_sd] = predict(gprMdl, P_grid);

    % Reshape predictions for plotting
    V_pred = reshape(V_pred, size(P1));
    V_sd = reshape(V_sd, size(P1));

    % Plot GP mean prediction
    figure;
    surf(P1, P2, V_pred, 'EdgeColor', 'none');
    hold on;
    plot3(P_init(:,1), P_init(:,2), V_init, 'ro', 'MarkerSize', 8, 'LineWidth', 2);
    xlabel('P_1');
    ylabel('P_2');
    zlabel('V');
    title('GP Mean Prediction');
    colormap('parula');
    colorbar;
    hold off;

    % Plot GP prediction uncertainty
    figure;
    surf(P1, P2, V_sd, 'EdgeColor', 'none');
    xlabel('P_1');
    ylabel('P_2');
    zlabel('Standard Deviation');
    title('GP Prediction Uncertainty');
    colormap('parula');
    colorbar;
end

% Dummy function for demonstration (replace with actual simulation)
