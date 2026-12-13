function Thetadot = proj(y, theta)
%PROJ Projection operator for the adaptive law (Lavretsky & Gibson, 2011).
%   Thetadot = PROJ(y, theta) returns the projected update y so that the
%   control parameter vector theta stays inside the convex set
%   f(theta) = (||theta||^2 - v^2) / (epsilon * v^2) <= 1.
%   Copy of the MATLAB Function blocks in models/mrac_projection_operator.slx
%   (the model uses v = 4 for k and theta1, and v = 1 for theta0 and theta2).

    
    epsilon=0.1;
    v=1;
    
    f_theta= (norm(theta)^2-v^2)/(epsilon*v^2);
    
    gradient_f =2*theta/(epsilon*v^2);

    if f_theta >0 && dot(y,gradient_f) >0
        Thetadot=y-gradient_f*gradient_f'*y*f_theta / norm(gradient_f)^2;
    else
        Thetadot=y;
    end
end