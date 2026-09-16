#ifndef ITARGETPROVIDER_H
#define ITARGETPROVIDER_H

#include "dto/Target.h"

namespace TargetProvider
{
    enum ProviderType : int
    {
        JSON,
        TEXT_FILE,
        UNKNOWN
    };
}

class ITargetProvider 
{
public:
    virtual void update(double simTime) = 0;
    virtual int getTargetCount()    const = 0;
    virtual int getTimeStepCount()  const = 0;
    virtual Target getTarget(int index) const = 0;
    virtual ~ITargetProvider() {}
};

#endif // ITARGETPROVIDER_H