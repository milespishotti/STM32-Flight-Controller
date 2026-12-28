

function [result, count, edges, channels] = analyze_log(file_path)



T = readtable(file_path);

yaw_rate = T.yaw_rate_measured;
throttle = T.throttle;

N = length(yaw_rate);

noise = zeros(N, 1);
m = zeros(N,1);


edges = 100:100:2100;

count = zeros(1, length(edges) - 1);

channels = ["gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z"];

result = zeros(length(edges) -1, length(channels));

for c = 1:length(channels)

    signal = T.(channels(c));



    for i = 6:length(yaw_rate)-5

        chunk = signal(i-5:i+5);

        current_m = mean(chunk);
        current_leftover = abs(signal(i) - current_m);

        noise(i) = current_leftover;
        m(i) = current_m;

    end

    for k = 1:length(edges)-1

        low = edges(k);
        high = edges(k + 1);

        keep = (throttle >= low) & (throttle < high) & (T.armed == 1);
        keep(1:5) = 0; keep(end-4:end) = 0;

        result(k, c) = mean(noise(keep));
        count(k) = sum(keep);


    end


end

end