

function [result, count, edges] = analyze_log(file_path)



T = readtable(file_path);

yaw_rate = T.yaw_rate_measured;
throttle = T.throttle;

N = length(yaw_rate);

noise = zeros(N, 1);
m = zeros(N,1);


edges = 100:100:2100;

result = zeros(1, length(edges) - 1);
count = zeros(1, length(edges) - 1);



for i = 6:length(yaw_rate)-5

    chunk = yaw_rate(i-5:i+5);

    current_m = mean(chunk);
    current_leftover = abs(yaw_rate(i) - current_m);

    noise(i) = current_leftover;
    m(i) = current_m;

end

for k = 1:length(edges)-1

    low = edges(k);
    high = edges(k + 1);

    keep = (throttle >= low) & (throttle < high);
    keep(1:5) = 0; keep(end-4:end) = 0;

    result(k) = mean(noise(keep));
    count(k) = sum(keep);


end


end

