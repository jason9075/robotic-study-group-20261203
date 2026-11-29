#include "SimArmGameMode.h"

#include "ArmRenderBridge.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/World.h"
#include "EngineUtils.h"

ASimArmGameMode::ASimArmGameMode()
{
    DefaultPawnClass = nullptr;  // nothing to possess: the view is a fixed CameraActor
    HUDClass = ASimArmHUD::StaticClass();
}

void ASimArmGameMode::StartPlay()
{
    const bool bHasBridge = static_cast<bool>(TActorIterator<AArmRenderBridge>(GetWorld()));
    if (!bHasBridge)
    {
        UE_LOG(LogTemp, Warning, TEXT("level has no ArmRenderBridge; spawning one"));
        GetWorld()->SpawnActor<AArmRenderBridge>();
    }
    Super::StartPlay();
}

void ASimArmHUD::DrawHUD()
{
    Super::DrawHUD();
    if (!Bridge.IsValid())
    {
        TActorIterator<AArmRenderBridge> It(GetWorld());
        if (It)
        {
            Bridge = *It;
        }
    }
    if (!Bridge.IsValid() || Canvas == nullptr || !Bridge->ShowOverlay())
    {
        return;
    }
    TArray<FString> Lines;
    Bridge->GetOverlayLines(Lines);
    UFont* Font = GEngine ? GEngine->GetMediumFont() : nullptr;
    const float Scale = FMath::Max(1.0F, Canvas->ClipY / 720.0F);
    const float LineHeight = 20.0F * Scale;
    const float Width = 720.0F * Scale;
    DrawRect(FLinearColor(0, 0, 0, 0.45F), 8.0F, 8.0F, Width, LineHeight * Lines.Num() + 12.0F);
    for (int32 i = 0; i < Lines.Num(); ++i)
    {
        const FLinearColor Color = Lines[i].StartsWith(TEXT("ERROR")) ? FLinearColor(1, 0.3F, 0.3F) : FLinearColor::White;
        DrawText(Lines[i], Color, 16.0F, 14.0F + LineHeight * i, Font, Scale);
    }
}
