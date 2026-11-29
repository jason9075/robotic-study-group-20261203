#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "SimArmGameMode.generated.h"

/** No pawn, overlay HUD, and an ArmRenderBridge even if the level forgot to place one. */
UCLASS()
class SIMARM_API ASimArmGameMode : public AGameModeBase
{
    GENERATED_BODY()

public:
    ASimArmGameMode();
    virtual void StartPlay() override;
};

/** Text overlay: source / seq / sim_time / scene mode, read from the bridge. */
UCLASS()
class SIMARM_API ASimArmHUD : public AHUD
{
    GENERATED_BODY()

public:
    virtual void DrawHUD() override;

private:
    TWeakObjectPtr<class AArmRenderBridge> Bridge;
};
