#ifndef MISSIONJSONWRITER_H
#define MISSIONJSONWRITER_H

#include "dto/MissionStep.h"
#include <string>
#include <vector>

bool writeMissionJson(const std::vector<MissionStep> &steps, const std::string &path);


#endif // MISSIONJSONWRITER_H