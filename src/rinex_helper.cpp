/**
* This file is part of gnss_modified.
*
* Copyright (C) 2021 Aerial Robotics Group, Hong Kong University of Science and Technology
* Author: CAO Shaozu (shaozu.cao@gmail.com)
*
* gnss_modified is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* gnss_modified is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with gnss_modified. If not, see <http://www.gnu.org/licenses/>.
*/

#include "rinex_helper.hpp"

namespace gnss_modified
{
    /* convert string to double  ----------------------------------------------------------
    * args   : std::string    num_str        I   input string
    * return : double value inside the string
    *-------------------------------------------------------------------------------------*/
    static double str2double(const std::string &num_str)
    {
        // replace character 'D' with 'e'
        size_t D_pos = num_str.find("D");
        std::string tmp_str = num_str;
        if (D_pos != std::string::npos)
            tmp_str = tmp_str.replace(D_pos, 1, "e");
        return std::stod(tmp_str);
    }

    GloEphemPtr rinex_line2glo_ephem(const std::vector<std::string> &ephem_lines, const uint32_t gpst_leap_seconds)
    {
        LOG_IF(FATAL, ephem_lines.size() != 4) << "GLO ephemeris record should contain 8 lines";
        LOG_IF(FATAL, ephem_lines[0].at(0) != 'R') << "Not a valid GLO ephemeris record";
        GloEphemPtr glo_ephem(new GloEphem());

        uint32_t prn = static_cast<uint32_t>(std::stoi(ephem_lines[0].substr(1, 2)));
        glo_ephem->sat = sat_no(SYS_GLO, prn);
        double epoch[6];
        epoch[0] = static_cast<double>(std::stoi(ephem_lines[0].substr(4, 4)));
        epoch[1] = static_cast<double>(std::stoi(ephem_lines[0].substr(9, 2)));
        epoch[2] = static_cast<double>(std::stoi(ephem_lines[0].substr(12, 2)));
        epoch[3] = static_cast<double>(std::stoi(ephem_lines[0].substr(15, 2)));
        epoch[4] = static_cast<double>(std::stoi(ephem_lines[0].substr(18, 2)));
        epoch[5] = static_cast<double>(std::stoi(ephem_lines[0].substr(21, 2)));
        glo_ephem->toe = epoch2time(epoch);
        glo_ephem->toe.time += gpst_leap_seconds;
        glo_ephem->tau_n = -1.0 * str2double(ephem_lines[0].substr(23, 19));
        glo_ephem->gamma = str2double(ephem_lines[0].substr(42, 19));

        // the second line
        glo_ephem->pos[0] = str2double(ephem_lines[1].substr(4, 19)) * 1e3;
        glo_ephem->vel[0] = str2double(ephem_lines[1].substr(23, 19)) * 1e3;
        glo_ephem->acc[0] = str2double(ephem_lines[1].substr(42, 19)) * 1e3;
        glo_ephem->health = static_cast<uint32_t>(str2double(ephem_lines[1].substr(61, 19)));

        // the third line
        glo_ephem->pos[1] = str2double(ephem_lines[2].substr(4, 19)) * 1e3;
        glo_ephem->vel[1] = str2double(ephem_lines[2].substr(23, 19)) * 1e3;
        glo_ephem->acc[1] = str2double(ephem_lines[2].substr(42, 19)) * 1e3;
        glo_ephem->freqo  = static_cast<int>(str2double(ephem_lines[2].substr(61, 19)));

        // the forth line
        glo_ephem->pos[2] = str2double(ephem_lines[3].substr(4, 19)) * 1e3;
        glo_ephem->vel[2] = str2double(ephem_lines[3].substr(23, 19)) * 1e3;
        glo_ephem->acc[2] = str2double(ephem_lines[3].substr(42, 19)) * 1e3;
        glo_ephem->age  = static_cast<uint32_t>(str2double(ephem_lines[3].substr(61, 19)));

        return glo_ephem;
    }

    EphemPtr rinex_line2ephem(const std::vector<std::string> &ephem_lines)
    {
        LOG_IF(FATAL, ephem_lines.size() != 8) << "Ephemeris record should contain 8 lines";
        uint32_t sat_sys = SYS_NONE;
        if      (ephem_lines[0].at(0) == 'G')    sat_sys = SYS_GPS;
        else if (ephem_lines[0].at(0) == 'C')    sat_sys = SYS_BDS;
        else if (ephem_lines[0].at(0) == 'E')    sat_sys = SYS_GAL;
        LOG_IF(FATAL, sat_sys == SYS_NONE) << "Satellite system is not supported: " << ephem_lines[0].at(0);

        EphemPtr ephem(new Ephem());
        uint32_t prn = static_cast<uint32_t>(std::stoi(ephem_lines[0].substr(1, 2)));
        ephem->sat = sat_no(sat_sys, prn);
        double epoch[6];
        epoch[0] = static_cast<double>(std::stoi(ephem_lines[0].substr(4, 4)));
        epoch[1] = static_cast<double>(std::stoi(ephem_lines[0].substr(9, 2)));
        epoch[2] = static_cast<double>(std::stoi(ephem_lines[0].substr(12, 2)));
        epoch[3] = static_cast<double>(std::stoi(ephem_lines[0].substr(15, 2)));
        epoch[4] = static_cast<double>(std::stoi(ephem_lines[0].substr(18, 2)));
        epoch[5] = static_cast<double>(std::stoi(ephem_lines[0].substr(21, 2)));
        ephem->toc = epoch2time(epoch);
        if (sat_sys == SYS_BDS)     ephem->toc.time += 14;     // BDS-GPS time correction
        ephem->af0 = str2double(ephem_lines[0].substr(23, 19));
        ephem->af1 = str2double(ephem_lines[0].substr(42, 19));
        ephem->af2 = str2double(ephem_lines[0].substr(61, 19));

        // the second line
        if (sat_sys == SYS_GPS)
            ephem->iode  = str2double(ephem_lines[1].substr(4, 19));
        ephem->crs       = str2double(ephem_lines[1].substr(23, 19));
        ephem->delta_n   = str2double(ephem_lines[1].substr(42, 19));
        ephem->M0        = str2double(ephem_lines[1].substr(61, 19));

        // the third line
        ephem->cuc = str2double(ephem_lines[2].substr(4, 19));
        ephem->e = str2double(ephem_lines[2].substr(23, 19));
        ephem->cus = str2double(ephem_lines[2].substr(42, 19));
        double sqrt_A = str2double(ephem_lines[2].substr(61, 19));
        ephem->A = sqrt_A * sqrt_A;

        // the forth line
        ephem->toe_tow = str2double(ephem_lines[3].substr(4, 19));
        ephem->cic = str2double(ephem_lines[3].substr(23, 19));
        ephem->OMG0 = str2double(ephem_lines[3].substr(42, 19));
        ephem->cis = str2double(ephem_lines[3].substr(61, 19));

        // the fifth line
        ephem->i0 = str2double(ephem_lines[4].substr(4, 19));
        ephem->crc = str2double(ephem_lines[4].substr(23, 19));
        ephem->omg = str2double(ephem_lines[4].substr(42, 19));
        ephem->OMG_dot = str2double(ephem_lines[4].substr(61, 19));

        // the sixth line
        ephem->i_dot = str2double(ephem_lines[5].substr(4, 19));
        if  (sat_sys == SYS_GAL)
        {
            uint32_t ephe_source = static_cast<uint32_t>(str2double(ephem_lines[5].substr(23, 19)));
            if (!(ephe_source & 0x01))  
            {
                // LOG(ERROR) << "not contain I/NAV E1-b info, skip this ephemeris";
                return ephem;   // only parse I/NAV E1-b ephemeris
            }
        }
        ephem->week = static_cast<uint32_t>(str2double(ephem_lines[5].substr(42, 19)));
        if (sat_sys == SYS_GPS || sat_sys == SYS_GAL)     ephem->toe = gpst2time(ephem->week, ephem->toe_tow);
        else if (sat_sys == SYS_BDS)                      ephem->toe = bdt2time(ephem->week, ephem->toe_tow+14);
        // if (sat_sys == SYS_GAL)     ephem->toe = gst2time(ephem->week, ephem->toe_tow);

        // the seventh line
        ephem->ura = str2double(ephem_lines[6].substr(4, 19));
        ephem->health = static_cast<uint32_t>(str2double(ephem_lines[6].substr(23, 19)));
        ephem->tgd[0] = str2double(ephem_lines[6].substr(42, 19));
        if (sat_sys == SYS_BDS || sat_sys == SYS_GAL)
            ephem->tgd[1] = str2double(ephem_lines[6].substr(61, 19));
        if (sat_sys == SYS_GPS)     ephem->iodc = str2double(ephem_lines[6].substr(61, 19));

        // the eighth line
        double ttr_tow = str2double(ephem_lines[7].substr(4, 19));
        // GAL week = GST week + 1024 + rollover, already align with GPS week!!!
        if      (sat_sys == SYS_GPS || sat_sys == SYS_GAL)   ephem->ttr = gpst2time(ephem->week, ttr_tow);
        else if (sat_sys == SYS_BDS)   ephem->ttr = bdt2time(ephem->week, ttr_tow);

        // convert time system to parameter GPST
        if (sat_sys == SYS_BDS)
        {
            uint32_t week = 0;
            ephem->toe_tow = time2gpst(ephem->toe, &week);
            ephem->week = week;
        }

        return ephem;
    }

    void rinex2ephems(const std::string &rinex_filepath, std::map<uint32_t, std::vector<EphemBasePtr>> &sat2ephem)
    {
        uint32_t gpst_leap_seconds = static_cast<uint32_t>(-1);
        std::ifstream ephem_file(rinex_filepath);
        std::string line;
        while(std::getline(ephem_file, line))
        {
            if (line.find("RINEX VERSION / TYPE") != std::string::npos && line.find("3.04") == std::string::npos)
            {
                LOG(ERROR) << "Only RINEX 3.04 is supported for observation file";
                return;
            }
            else if (line.find("LEAP SECONDS") != std::string::npos && line.find("BDS") == std::string::npos)
                gpst_leap_seconds = static_cast<uint32_t>(std::stoi(line.substr(4, 6)));
            else if (line.find("END OF HEADER") != std::string::npos)
                break;
        }
        LOG_IF(FATAL, gpst_leap_seconds == static_cast<uint32_t>(-1)) << "No leap second record found";

        while(std::getline(ephem_file, line))
        {
            if (line.at(0) == 'G' || line.at(0) == 'C' || line.at(0) == 'E')
            {
                std::vector<std::string> ephem_lines;
                ephem_lines.push_back(line);
                for (size_t i = 0; i < 7; ++i)
                {
                    std::getline(ephem_file, line);
                    ephem_lines.push_back(line);
                }
                EphemPtr ephem = rinex_line2ephem(ephem_lines);
                if (!ephem || ephem->ttr.time == 0)  continue;
                if (sat2ephem.count(ephem->sat) == 0)
                    sat2ephem.emplace(ephem->sat, std::vector<EphemBasePtr>());
                sat2ephem.at(ephem->sat).push_back(ephem);
            }
            else if (line.at(0) == 'R')
            {
                std::vector<std::string> ephem_lines;
                ephem_lines.push_back(line);
                for (size_t i = 0; i < 3; ++i)
                {
                    std::getline(ephem_file, line);
                    ephem_lines.push_back(line);
                }
                GloEphemPtr glo_ephem = rinex_line2glo_ephem(ephem_lines, gpst_leap_seconds);
                if (sat2ephem.count(glo_ephem->sat) == 0)
                    sat2ephem.emplace(glo_ephem->sat, std::vector<EphemBasePtr>());
                sat2ephem.at(glo_ephem->sat).push_back(glo_ephem);
            }
        }
    }

    ObsPtr rinex_line2obs(const std::string rinex_str, 
        const std::map<uint8_t, std::vector<std::string>> &sys2type)
    {
        // std::cout<<rinex_str<<std::endl;
        ObsPtr obs;
        uint8_t sys_char = rinex_str.at(0);
        if (char2sys.count(sys_char) == 0)   return obs;
        obs.reset(new Obs());
        uint32_t sys = char2sys.at(sys_char);
        uint32_t prn = static_cast<uint32_t>(std::stoi(rinex_str.substr(1, 2)));
        // std::cout<<"[Debug]This stallite is:"<<sys_char<<prn<<std::endl;
        obs->sat = sat_no(sys, prn);
        std::map<double, uint32_t> freq2idx;
        std::vector<std::string> date_types = sys2type.at(sys_char);
        uint32_t line_offset = 3;
        for (auto type : date_types) //比如GPS对应C1C L1C D1C S1C C2S L2S D2S S2S，循环8次
        {
            // std::cout<<"[Debug]type:"<<type<<std::endl;
            std::string field_str = rinex_str.substr(line_offset, 14);//读取第type个观测值，type是类型比如C1C
            line_offset += 14 + 2;
            if (field_str.find_first_not_of(' ') == std::string::npos){
                // std::cout<<"[Debug]This observation in this line is empty"<<std::endl;
                continue;
            }
            const double field_value = stod(field_str);//得到观测值的double型
            std::stringstream ss;
            ss << sys_char << type.at(1);//这里是取出卫星系统标记，比如G，然后取出type的第2个字符，比如C1C的1,得到G1，表示GPS的第1个频段
            const double freq = type2freq.at(ss.str());//获取这个频段对应的频率值，type2freq是一个字典键是"G1"这样的字符串，值是频率值
            uint32_t freq_idx = static_cast<uint32_t>(-1);//初始化频率索引为无效值
            if (freq2idx.count(freq) == 0)//该频率还没有存入freq2idx字典
            {
                obs->freqs.push_back(freq);
                // std::cout<<"freq："<<freq<<"ss.str()："<<ss.str()<<std::endl;
                // std::cout<<"[Debug]obs->freqs.size():"<<obs->freqs.size()<<std::endl;
                // std::cout<<"[Debug]type:"<<type<<std::endl;
                freq_idx = obs->freqs.size()-1;//就是最大索引，比如freqs的大小为3,则最大索引为2，也就是当前频率在所有频率中的顺序
                freq2idx.emplace(freq, freq_idx);//建立频率值-索引
            }
            else//该频率已经存入字典
            {
                freq_idx = freq2idx.at(freq);//得到该频率的索引，就是直接查找 键==freq 时的值
            }
            // std::cout<<"[Debug]freq_idx:"<<freq_idx<<std::endl;
            if (type.at(0) == 'L')//载波
                // obs->cp[freq_idx] = field_value;
                obs->cp.emplace_back(field_value);
            else if (type.at(0) == 'C')//伪距
                // obs->psr[freq_idx] = field_value;
                obs->psr.emplace_back(field_value);
            else if (type.at(0) == 'D')//多普勒
                obs->dopp.emplace_back(field_value);
            else if (type.at(0) == 'S')//信噪比
                obs->CN0.emplace_back(field_value);
            else
                LOG(FATAL) << "Unrecognized measurement type " << type.at(0);
        }
        // fill in other fields
        uint32_t num_freqs = obs->freqs.size();
        LOG_IF(FATAL, num_freqs < obs->CN0.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->CN0), num_freqs-obs->CN0.size(), 0);
        LOG_IF(FATAL, num_freqs < obs->LLI.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->LLI), num_freqs-obs->LLI.size(), 0);
        LOG_IF(FATAL, num_freqs < obs->code.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->code), num_freqs-obs->code.size(), 0);
        LOG_IF(FATAL, num_freqs < obs->psr.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->psr), num_freqs-obs->psr.size(), 0);
        LOG_IF(FATAL, num_freqs < obs->psr_std.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->psr_std), num_freqs-obs->psr_std.size(), 0.08);//伪距观测值标准差
        LOG_IF(FATAL, num_freqs < obs->cp.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->cp), num_freqs-obs->cp.size(), 0);
        LOG_IF(FATAL, num_freqs < obs->cp_std.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->cp_std), num_freqs-obs->cp_std.size(), 0.04);//载波观测值标准差
        LOG_IF(FATAL, num_freqs < obs->dopp.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->dopp), num_freqs-obs->dopp.size(), 0);
        LOG_IF(FATAL, num_freqs < obs->dopp_std.size()) << "Suspicious observation field.\n";
        std::fill_n(std::back_inserter(obs->dopp_std), num_freqs-obs->dopp_std.size(), 0.128);//多普勒观测值标准差
        LOG_IF(FATAL, num_freqs < obs->status.size()) << "Suspicious observation field.\n";
        // std::fill_n(std::back_inserter(obs->status), num_freqs-obs->status.size(), 0x0F);
        std::fill_n(std::back_inserter(obs->status), num_freqs-obs->status.size(), 7);//设置状态值为7

        return obs;
    }

    // TODO: GLONASS slot number
    void rinex2obs(const std::string &rinex_filepath, std::vector<std::vector<ObsPtr>> &rinex_meas)
    {
        std::ifstream obs_file(rinex_filepath);
        std::string rinex_line;

        // parse header
        std::map<uint8_t, std::vector<std::string>> sys2type;
        uint8_t sys_char = 0;
        while (std::getline(obs_file, rinex_line))
        {
            if (rinex_line.find("RINEX VERSION / TYPE") != std::string::npos && rinex_line.find("3.04") == std::string::npos)
            {
                LOG(ERROR) << "Only RINEX 3.04 is supported for observation file";
                return;
            }
            else if (rinex_line.find("SYS / # / OBS TYPES") != std::string::npos)
            {
                if (rinex_line.at(0) != ' ')
                {
                    sys_char = rinex_line.at(0);
                    sys2type.emplace(sys_char, std::vector<std::string>());
                }
                for (size_t i = 0; i < 13; ++i)
                    if (rinex_line.substr(7+4*i, 3) != "   ")
                        sys2type.at(sys_char).emplace_back(rinex_line.substr(7+4*i, 3));
            }
            else if (rinex_line.find("END OF HEADER") != std::string::npos)  break;
        }

        while (std::getline(obs_file, rinex_line))
        {
            LOG_IF(FATAL, rinex_line.at(0) != '>') << "Invalid Observation record " << rinex_line;
            LOG_IF(FATAL, rinex_line.at(31) != '0') << "Invalid Epoch data " << rinex_line.at(31)-48;
            std::vector<double> epoch_time;
            epoch_time.emplace_back(std::stod(rinex_line.substr(2, 4)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(7, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(10, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(13, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(16, 2)));
            epoch_time.emplace_back(std::stod(rinex_line.substr(18, 11)));
            gtime_t obs_time = epoch2time(&(epoch_time[0]));
            const int num_obs = std::stoi(rinex_line.substr(32, 3));
            std::vector<ObsPtr> meas;
            for (int i = 0; i < num_obs; ++i)
            {
                LOG_IF(FATAL, !std::getline(obs_file, rinex_line)) << "Incomplete RINEX file";
                ObsPtr obs = rinex_line2obs(rinex_line, sys2type);
                if (!obs || obs->freqs.empty())  continue;
                obs->time = obs_time;
                meas.emplace_back(obs);
            }
            rinex_meas.emplace_back(meas);
        }
    }

    void rinex2iono_params(const std::string &rinex_filepath, std::vector<double> &iono_params)
    {
        iono_params.resize(8);
        std::ifstream file(rinex_filepath);
        std::string line;

        // check first line, mainly RINEX version
        if (!(std::getline(file, line) && line.find("RINEX VERSION")  != std::string::npos 
                && line.find("3.04") != std::string::npos))
        {
            LOG(ERROR) << "Only RINEX 3.04 is supported";
            return;
        }

        bool find_alpha = false, find_beta = false;
        while(std::getline(file, line))
        {
            if (line.find("IONOSPHERIC CORR") != std::string::npos && line.find("GPSA") != std::string::npos)
            {

                // parse ion alpha value
                for (size_t i = 0; i < 4; ++i)
                {
                    std::string value_str = line.substr(i*12+5, 12);
                    iono_params[i] = str2double(value_str);
                }
                find_alpha = true;
            }
            else if (line.find("IONOSPHERIC CORR") != std::string::npos && line.find("GPSB") != std::string::npos)
            {
                // parse ion beta value
                for (size_t i = 0; i < 4; ++i)
                {
                    std::string value_str = line.substr(i*12+5, 12);
                    iono_params[i+4] = str2double(value_str);
                }
                find_beta = true;
            }

            if(find_alpha && find_beta)
                break;
        }
        file.close();
    }

    int obs_index(const uint32_t sys, const double freq)
    {
        if (sys == SYS_GPS)
        {
            if (freq == FREQ1)          return 0;
            else if (freq == FREQ2)     return 1;
        }
        else if (sys == SYS_GLO)
        {
            if (freq <= (FREQ1_GLO+6*DFRQ1_GLO))        return 0;
            else if (freq <= (FREQ2_GLO+6*DFRQ2_GLO))   return 1;
        }
        else if (sys == SYS_GAL)
        {
            if (freq == FREQ1)          return 0;
            else if (freq == FREQ7)     return 1;
        }
        else if (sys == SYS_BDS)
        {
            if (freq == FREQ1_BDS)          return 0;
            else if (freq == FREQ2_BDS)     return 1;
        }
        return -1;
    }

    double index_freq(const ObsPtr &obs, const int band_idx, int &freq_idx)
    {
        freq_idx = -1;      // set frequency index of `obs->freqs` invalid
        const uint32_t sys = satsys(obs->sat, NULL);

        // calculate target band frequency
        double freq_min = 0;
        double freq_max = 0;
        if (sys == SYS_GPS && band_idx == 0)
        {
            freq_min = freq_max = FREQ1;
        }
        else if (sys == SYS_GPS && band_idx == 1)
        {
            freq_min = freq_max = FREQ2;
        }
        else if (sys == SYS_GLO && band_idx == 0)
        {
            freq_min = FREQ1_GLO-7*DFRQ1_GLO;
            freq_max = FREQ1_GLO+6*DFRQ1_GLO;
        }
        else if (sys == SYS_GLO && band_idx == 1)
        {
            freq_min = FREQ2_GLO-7*DFRQ2_GLO;
            freq_max = FREQ2_GLO+6*DFRQ2_GLO;
        }
        else if (sys == SYS_GAL && band_idx == 0)
        {
            freq_min = freq_max = FREQ1;
        }
        else if (sys == SYS_GAL && band_idx == 1)
        {
            freq_min = freq_max = FREQ7;
        }
        else if (sys == SYS_BDS && band_idx == 0)
        {
            freq_min = freq_max = FREQ1_BDS;
        }
        else if (sys == SYS_BDS && band_idx == 1)
        {
            freq_min = freq_max = FREQ2_BDS;
        }

        // check if target frequency exists or not
        for (uint32_t i = 0; i < obs->freqs.size(); ++i)
        {
            if (obs->freqs[i] >= freq_min && obs->freqs[i] <= freq_max)
            {
                freq_idx = static_cast<int>(i);
                return obs->freqs[i];
            }
        }

        return -1.0;
    }

    std::map<uint32_t, int> get_glo_freqo(const std::vector<std::vector<ObsPtr>> &gnss_meas)
    {
        std::map<uint32_t, int> sat2freqo;
        for (auto &meas : gnss_meas)
        {
            for (auto &obs : meas)
            {
                const uint32_t sys = satsys(obs->sat, NULL);
                if (sys != SYS_GLO)     continue;

                for (double freq : obs->freqs)
                {
                    if (freq > FREQ1_GLO-8*DFRQ1_GLO && freq < FREQ1_GLO+7*DFRQ1_GLO)
                    {
                        const int freqo = round((freq-FREQ1_GLO)/DFRQ1_GLO);
                        sat2freqo.emplace(obs->sat, freqo);
                    }
                    else if (freq > FREQ2_GLO-8*DFRQ2_GLO && freq < FREQ2_GLO+7*DFRQ2_GLO)
                    {
                        const int freqo = round((freq-FREQ2_GLO)/DFRQ2_GLO);
                        sat2freqo.emplace(obs->sat, freqo);
                    }
                }
            }
        }
        return sat2freqo;
    }

    void obs2rinex(const std::string &rinex_filepath, 
        const std::vector<std::vector<ObsPtr>> &gnss_meas)
    {
        FILE *fp = fopen(rinex_filepath.c_str(), "w");
        // std::cout << "filepath：" << rinex_filepath << std::endl;
        // if (fp == NULL) {
        //     std::cerr << "Error: 无法打开输出文件！路径：" << rinex_filepath << std::endl;
        //     std::cerr << "原因：目录不存在/权限不足/路径是目录而非文件" << std::endl;
        //     return; // 终止函数，避免段错误
        // }

        fprintf(fp, "%9.2f%-11s%-20s%-20s%-20s\n", 3.04, "", "OBSERVATION DATA", 
            "M: Mixed", "RINEX VERSION / TYPE");
        std::time_t time_ptr;
        time_ptr = time(NULL);
        tm *tm_utc = gmtime(&time_ptr);
        char date_str[256];
        sprintf(date_str, "%4d%02d%02d %02d%02d%02d UTC", tm_utc->tm_year+1900, tm_utc->tm_mon+1, 
            tm_utc->tm_mday, tm_utc->tm_hour, tm_utc->tm_min, tm_utc->tm_sec);
        fprintf(fp, "%-20.20s%-20.20s%-20.20s%-20s\n","gnss_modified obs2rinex", "", date_str,
            "PGM / RUN BY / DATE");
        fprintf(fp, "%-60.60s%-20s\n", "", "MARKER NAME");
        fprintf(fp, "%-20.20s%-40.40s%-20s\n", "", "", "MARKER NUMBER");
        fprintf(fp, "%-20.20s%-40.40s%-20s\n", "", "", "MARKER TYPE");
        fprintf(fp, "%-20.20s%-40.40s%-20s\n", "", "", "OBSERVER / AGENCY");
        fprintf(fp, "%-20.20s%-20.20s%-20.20s%-20s\n", "", "", "", "REC # / TYPE / VERS");
        fprintf(fp, "%-20.20s%-20.20s%-20.20s%-20s\n", "", "", "", "ANT # / TYPE");
        // ignore approximate position
        fprintf(fp, "%-14.14s%-14.14s%-14.14s%-18s%-20s\n", "", "", "", "", "APPROX POSITION XYZ");
        fprintf(fp, "%-14.14s%-14.14s%-14.14s%-18s%-20s\n", "", "", "", "", "ANTENNA: DELTA H/E/N");

        // observation type, hard code here
        // only support dual-frequency record without the knowledge of signal type
        fprintf(fp, "%c  %3d %3s %3s %3s %3s %3s %3s %3s %3s%20s  %-20s\n", 'G', 8, "C1C", "L1C", 
            "D1C", "S1C", "C2S", "L2S", "D2S", "S2S", "", "SYS / # / OBS TYPES ");
        fprintf(fp, "%c  %3d %3s %3s %3s %3s %3s %3s %3s %3s%20s  %-20s\n", 'R', 8, "C1C", "L1C", 
            "D1C", "S1C", "C2C", "L2C", "D2C", "S2C", "", "SYS / # / OBS TYPES ");
        fprintf(fp, "%c  %3d %3s %3s %3s %3s %3s %3s %3s %3s%20s  %-20s\n", 'E', 8, "C1C", "L1C", 
            "D1C", "S1C", "C7Q", "L7Q", "D7Q", "S7Q", "", "SYS / # / OBS TYPES ");
        fprintf(fp, "%c  %3d %3s %3s %3s %3s %3s %3s %3s %3s%20s  %-20s\n", 'C', 8, "C2I", "L2I", 
            "D2I", "S2I", "C7I", "L7I", "D7I", "S7I", "", "SYS / # / OBS TYPES ");
        
        if (!gnss_meas.empty())
        {
            int front_idx = -1;
            while(gnss_meas[++front_idx].empty());
            const gtime_t start_time = gnss_meas[front_idx].front()->time;
            double ep[6];
            time2epoch(start_time, ep);
            fprintf(fp, "  %04.0f%6.0f%6.0f%6.0f%6.0f%13.7f     %-12s%-20s\n", ep[0], 
                ep[1], ep[2], ep[3], ep[4], ep[5], "GPS", "TIME OF FIRST OBS");
            int back_idx = static_cast<int>(gnss_meas.size());
            while(gnss_meas[--back_idx].empty());
            const gtime_t end_time = gnss_meas[back_idx].front()->time;
            time2epoch(end_time, ep);
            fprintf(fp, "  %04.0f%6.0f%6.0f%6.0f%6.0f%13.7f     %-12s%-20s\n", ep[0], 
                ep[1], ep[2], ep[3], ep[4], ep[5], "GPS", "TIME OF LAST OBS");
        }
        fprintf(fp,"%c %-58s%-20s\n",'G',"","SYS / PHASE SHIFT");
        fprintf(fp,"%c %-58s%-20s\n",'R',"","SYS / PHASE SHIFT");
        fprintf(fp,"%c %-58s%-20s\n",'E',"","SYS / PHASE SHIFT");
        fprintf(fp,"%c %-58s%-20s\n",'C',"","SYS / PHASE SHIFT");

        // add GLONASS SLOT / FRQ #
        std::map<uint32_t, int> glo_sat2freqo = get_glo_freqo(gnss_meas);
        auto glo_sat2freqo_it = glo_sat2freqo.begin();
        const int num_glo_sats = static_cast<int>(glo_sat2freqo.size());
        for (int i = 0; i < (num_glo_sats<=0?1:(num_glo_sats-1)/8+1); ++i)
        {
            if (i == 0)
                fprintf(fp, "%3d", num_glo_sats);
            else
                fprintf(fp, "%3s", "");
            for (int j = 0; j < 8; ++j)
            {
                if (i*8+j < num_glo_sats)
                {
                    fprintf(fp, " %3s %2d", sat2str(glo_sat2freqo_it->first).c_str(), glo_sat2freqo_it->second);
                    ++ glo_sat2freqo_it;
                }
                else
                {
                    fprintf(fp, " %6s", "");
                }
            }
            fprintf(fp, " %-20s\n", "GLONASS SLOT / FRQ #");
        }
        fprintf(fp," C1C    0.000 C1P    0.000 C2C    0.000 C2P    0.000        GLONASS COD/PHS/BIS \n");
        fprintf(fp,"%-60.60s%-20s\n","","END OF HEADER");

        // write data
        for (auto &meas : gnss_meas)
        {
            if (meas.empty())         continue;
            double ep[6];
            time2epoch(meas[0]->time, ep);
            fprintf(fp, "> %04.0f %2.0f %2.0f %2.0f %2.0f%11.7f  %d%3d%21s\n", 
                ep[0], ep[1], ep[2], ep[3], ep[4], ep[5], 0, static_cast<int>(meas.size()), "");
            
            std::vector<ObsPtr> sorted_meas(meas);
            std::sort(sorted_meas.begin(), sorted_meas.end(), [](ObsPtr o1, ObsPtr o2) {
                return o1->sat < o2->sat;
            });
            
            for (auto &obs : sorted_meas)
            {
                std::string sat_str = sat2str(obs->sat);
                fprintf(fp, "%3s", sat_str.c_str());
                for (int k = 0; k < 2; ++k)
                {
                    int freq_idx = -1;
                    const double freq = index_freq(obs, k, freq_idx);
                    if (freq < 0)
                    {
                        fprintf(fp, "%16s%16s%16s%16s", "", "", "", "");
                    }
                    else 
                    {
                        fprintf(fp, "%14.3f%2s", obs->psr[freq_idx], "");
                        fprintf(fp, "%14.3f%2s", obs->cp[freq_idx], "");
                        fprintf(fp, "%14.3f%2s", obs->dopp[freq_idx], "");
                        fprintf(fp, "%14.3f%2s", obs->CN0[freq_idx], "");
                    }
                }
                fprintf(fp, "\n");
            }
        }

        fclose(fp);
    }

    //2026年2月8日，然后放弃了
    void ephem2rinex(const std::string &rinex_filepath, 
        const std::vector<EphemPtr> &ephems){
        FILE *fp = fopen(rinex_filepath.c_str(), "w");


        // 写入文件头...
        fprintf(fp, "%9.2f%-11s%-20s%-20s%-20s\n", 3.04, "", "N: GNSS NAV DATA", "M: Mixed", "RINEX VERSION / TYPE");
        // ... 其他头信息（PGM / DATE 等，可复用 obs2rinex 的逻辑）

        fprintf(fp, "%-60s%-20s\n", "", "END OF HEADER");

        // 对星历排序
        std::vector<EphemPtr> sorted = ephems;
        std::sort(sorted.begin(), sorted.end(), [](const EphemPtr &a, const EphemPtr &b) {
            if (a->sat != b->sat) return a->sat < b->sat;
            return a->toe_tow < b->toe_tow;
        });

        fclose(fp);
    }




}   // namespace gnss_modified
