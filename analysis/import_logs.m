clear, clc, close all;

destination_folder = "C:\Users\miles\OneDrive\Documents\STM32 Projects\STM32_Flight_Controller\Test_Logs";
source_folder = "E:\";


files = dir("E:\LOG*.CSV");



for b = 1:length(files)

    name = string(files(b).name);


    source_file = fullfile(source_folder, name);
    destination_file = fullfile(destination_folder, name);

    k = 2;


    while (isfile(destination_file)) && (~isequal(fileread(destination_file), fileread(source_file)))

        [~, base, ext] = fileparts(name);
        candidate = base + "_" + k + ext;
        destination_file = fullfile(destination_folder, candidate);
        k = k + 1;

    end

    [~, base, ext] = fileparts(destination_file);
    saved_name = base + ext;

    exists = isfile(destination_file);


    if ~exists

        try
            copyfile(source_file, destination_file);
            fprintf("Copied: %s\n", saved_name);

            [result, count, edges, channels] = analyze_log(destination_file);

            summary_folder = "C:\Users\miles\OneDrive\Documents\STM32 Projects\STM32_Flight_Controller\analysis\noise_analysis_logs";

            summary_file = fullfile(summary_folder, "noise_summary.csv");

            if isfile(summary_file)
                summary = readtable(summary_file, "TextType", "string");
            else
                summary = table();
            end


            for i = 1:length(edges) - 1

                low = edges(i);
                n = count(i);

                row = [table(saved_name, low, n), array2table(result(i,:), "VariableNames", channels)];
                summary = [summary; row];

            end

            writetable(summary, summary_file);


        catch err
            fprintf("Skipped: %s: %s\n", saved_name, err.message);
        end


    end


end