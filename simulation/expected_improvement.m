function EI = expected_improvement(P, gprMdl, fmin)
    if size(P,1)==1
        P = reshape(P, 1, []);
    end
    [mu, sigma] = predict(gprMdl, P);
    sigma = max(sigma, 1e-8);  % جلوگیری از تقسیم بر صفر

    Z = (fmin - mu) ./ sigma;
    EI = (fmin - mu) .* normcdf(Z) + sigma .* normpdf(Z);
end
