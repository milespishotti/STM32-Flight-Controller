clc, close all;


T = readtable("C:\Users\miles\OneDrive\Documents\STM32 Projects\STM32_Flight_Controller\Test_Logs\LOG252.CSV");

yaw_rate = T.yaw_rate_measured;
throttle = T.throttle;

N = length(yaw_rate);

noise = zeros(N, 1);
m = zeros(N,1);

for i = 6:length(yaw_rate)-5

    chunk = yaw_rate(i-5:i+5);

    current_m = mean(chunk);
    current_leftover = abs(yaw_rate(i) - current_m);

    noise(i) = current_leftover;
    m(i) = current_m;

end


figure;
hold on;

plot(yaw_rate, 'DisplayName', 'Signal');
plot(noise, 'DisplayName', 'Leftover');
plot(m, 'DisplayName', 'Mean');
plot(throttle, 'DisplayName', 'Throttle');
xlim([690, 770']);
legend show;
grid on;

keep = (throttle > 575) & (throttle < 635);
keep(1:5) = 0; keep(end-6:end) = 0;

result = mean(noise(keep));


fprintf("Noise Average: %0.4f\n", result);
fprintf("Samples in Throttle Range: %d\n", sum(keep));