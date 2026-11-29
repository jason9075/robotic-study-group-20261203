#pragma once

#include "Commandlets/Commandlet.h"
#include "CoreMinimal.h"
#include "LinkPoseProbeCommandlet.generated.h"

/**
 * CPU-only checks of everything the renderer does except drawing pixels:
 *
 *   UnrealEditor-Cmd SimArm.uproject -run=LinkPoseProbe -SelfTest [-Recording=x.jsonl] [-Listen=3 -PosePort=15700]
 *       [-Out=report.json] -nullrhi -unattended
 *
 *   -SelfTest   ToUnreal() known cases + composition identity, URDF parse, every visual mesh asset loads
 *   -Recording  parse every link-pose-v1 line, check schema and link names against the URDF
 *   -Listen     bind the UDP port for N s, drain at 60 Hz like the renderer, report what arrived
 */
UCLASS()
class ULinkPoseProbeCommandlet : public UCommandlet
{
    GENERATED_BODY()

public:
    ULinkPoseProbeCommandlet();
    virtual int32 Main(const FString& Params) override;
};
