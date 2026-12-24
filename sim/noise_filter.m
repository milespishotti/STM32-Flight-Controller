clc, clear, close all;


%{
This sim shows that the adding a low pass filter on the rate helps
remove some of the noise coming in through using the gyro's measured rate
for the damping term. Adding a tau to the filter comes with the tradeoff of
less jitter in the filtered rate but slightly more wobble. However, you
have to make sure that the total lag (filter tau and motor tau) needs to be
less than the kd/kp ratio so that the controller isn't delayed by a phase,
ending up oscillating instead of settling at a point


%}


time_step = 0.001;
controller_time_step = 10 * time_step;
time = 0:time_step:3;
I = 0.004; % kg * m^2

angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));
commanded_torque = zeros(1, length(time));


alpha = 0;
current_commanded_torque = 0;
delivered_torque = 0;
current_time = 0;
filtered_rate = 0;
raw_rate = 0;
current_angle = deg2rad(10);

setpoint = 0;
angle_error = 0;
previous_error = 0;

Kp = 0.5; % N*m per radian
Kd = 2 * sqrt(I * Kp);

tau_torque = 0.05;
tau_filter = [0, 0.02, 0.5];

figure;
subplot(2,1,1);
hold on;
subplot(2,1,2);
hold on;



for k = 1:length(tau_filter)

    angle = zeros(1, length(time));
    rate = zeros(1, length(time));
    torque = zeros(1, length(time));
    commanded_torque = zeros(1, length(time));

    alpha = 0;
    current_commanded_torque = 0;
    delivered_torque = 0;
    current_time = 0;
    filtered_rate = 0;
    raw_rate = 0;
    current_rate = 0;
    current_angle = deg2rad(10);

    setpoint = 0;
    angle_error = 0;
    previous_error = 0;

    rng(1);
    noise = 0.05*randn(1, length(time));

    counter = 0;


    for i = 1:length(time)



        if counter == 9
            angle_error = setpoint - current_angle;

            raw_rate = current_rate + noise(i);

            if tau_filter(k) == 0
                filtered_rate = raw_rate;
            else
                filtered_rate = filtered_rate + ((raw_rate - filtered_rate) / tau_filter(k)) * controller_time_step;
            end
            current_commanded_torque = Kp * angle_error - Kd * filtered_rate;
            previous_error = angle_error;

            counter = 0;
        else
            counter = counter + 1;
        end

        delivered_torque = delivered_torque + ((current_commanded_torque - delivered_torque) / tau_torque) * time_step;



        torque(i) = delivered_torque;
        commanded_torque(i) = current_commanded_torque;


        alpha = delivered_torque / I;
        current_rate = current_rate + alpha * time_step;
        rate(i) = current_rate;
        current_angle = current_angle + current_rate * time_step;
        angle(i) = current_angle;


    end
    subplot(2,1,1);
    plot(time, rad2deg(angle), 'DisplayName', sprintf('Tau (filter) = %.4f', tau_filter(k)))
    ylim([-15,15]);

    ct_after2 = commanded_torque(time > 2);
    ct_std = std(ct_after2);
    fprintf('tau_filter = %.3f, std = %.5f\n', tau_filter(k), ct_std);


    subplot(2,1,2);
    plot(time, commanded_torque, 'DisplayName', sprintf('Tau (filter) = %.4f', tau_filter(k)))
    ylim([-0.02, 0.02]);
    xlim([2, 3]);


end

subplot(2,1,1);
legend show;
grid on;
xlabel('time');
ylabel('angle');


subplot(2,1,2);
legend show;
grid on;
xlabel('time');
ylabel('commanded torque');

