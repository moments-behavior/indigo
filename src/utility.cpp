#include "utility.h"

std::vector<std::string> string_split(std::string s, std::string delimiter)
{
    size_t pos_start = 0, pos_end, delim_len = delimiter.length();
    std::string token;
    std::vector<std::string> res;

    while ((pos_end = s.find(delimiter, pos_start)) != std::string::npos)
    {
        token = s.substr(pos_start, pos_end - pos_start);
        pos_start = pos_end + delim_len;
        res.push_back(token);
    }

    res.push_back(s.substr(pos_start));
    return res;
}


// Get current date/time, format is YYYY-MM-DD.HH:mm:ss
// void current_date_time(char* buf, int size_of_buf) {
//     time_t     now = time(0);
//     struct tm  tstruct;
//     tstruct = *localtime(&now);
//     strftime(buf, size_of_buf, "%Y_%m_%d_%X", &tstruct);
// }

void current_date_time(char* filename) {
    time_t     now = time(0);
    struct tm  tstruct;
    char       buf[80];
    tstruct = *localtime(&now);
    strftime(buf, sizeof(buf), "%Y:%m:%d:%X", &tstruct);
    
    std::string delimiter = ":";

    std::string s(buf);
    size_t pos_start = 0, pos_end, delim_len = delimiter.length();
    std::string token;
    std::vector<std::string> res;

    while ((pos_end = s.find(delimiter, pos_start)) != std::string::npos) {
        token = s.substr (pos_start, pos_end - pos_start);
        pos_start = pos_end + delim_len;
        res.push_back (token);
    }

    res.push_back (s.substr (pos_start));
    std::string final_string;

    for (int i = 0; i < res.size(); i++) {
        if (i!=0) {
            final_string += "_";
        }
        final_string += res[i];
    }
    strcpy(filename, final_string.c_str());
}

void my_spdlog_custom_flags()
{    
    auto formatter = std::make_unique<spdlog::pattern_formatter>();
    formatter->add_flag<my_formatter_flag>('*').set_pattern("%n,%*,%^%l%$,%v");
    spdlog::set_formatter(std::move(formatter));
}
