%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [pinkNoise] = lib_generatePinkNoise4(len, biasInstability, deltaTime)
%lib_generatePinkNoise Summary of this function goes here
%   Detailed explanation goes here

    pinkNoise = zeros(1, len);

    a = [3.7263703996, -5.1839351397, 3.1887538680, -0.7311891282];
    b = [0.9354057741, -2.9850466277, 3.3940470875, -1.5743519333, 0.2299457555];

    A_FF = [0, 1, 0, 0;
            0, 0, 1, 0;
            0, 0, 0, 1;
            a(4), a(3), a(2), a(1)];
     
     H_FF = [b(5) + b(1) * a(4), b(4) + b(1) * a(3), b(3) + b(1) * a(2), b(2) + b(1) * a(1)];

     sqrtDt = sqrt(deltaTime);
     noiseSigma = biasInstability / sqrtDt;

     noise_prev = noiseSigma * randn;
     z_prev = zeros(4, 1);

     for i=1:1:len
         z_new = A_FF * z_prev + [0; 0; 0; noise_prev];

         noise_new = noiseSigma * randn;
         pinkNoise(i) = sqrtDt * (H_FF * z_new + b(1) * noise_new);

         z_prev = z_new;
         noise_prev = noise_new;
     end
end

