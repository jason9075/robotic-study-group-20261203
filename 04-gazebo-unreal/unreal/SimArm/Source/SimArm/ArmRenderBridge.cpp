#include "ArmRenderBridge.h"

#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "UnrealClient.h"

DEFINE_LOG_CATEGORY_STATIC(LogArmRender, Log, All);

namespace
{
const TCHAR* const BaseMaterialPath = TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial");
const TCHAR* const ObjectTagPrefix = TEXT("linkpose:");

bool ReadScenePose(const TSharedPtr<FJsonObject>& Obj, FVector& OutP, FQuat& OutQ)
{
    const TArray<TSharedPtr<FJsonValue>>* P = nullptr;
    const TArray<TSharedPtr<FJsonValue>>* Q = nullptr;
    if (!Obj.IsValid() || !Obj->TryGetArrayField(TEXT("p"), P) || !Obj->TryGetArrayField(TEXT("q"), Q) ||
        P->Num() != 3 || Q->Num() != 4)
    {
        return false;
    }
    OutP = FVector((*P)[0]->AsNumber(), (*P)[1]->AsNumber(), (*P)[2]->AsNumber());
    OutQ = SimArm::QuatFromWxyz((*Q)[0]->AsNumber(), (*Q)[1]->AsNumber(), (*Q)[2]->AsNumber(), (*Q)[3]->AsNumber());
    return true;
}
}  // namespace

AArmRenderBridge::AArmRenderBridge()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    Root->SetMobility(EComponentMobility::Movable);
    RootComponent = Root;
}

ESimArmSceneMode AArmRenderBridge::ParseSceneMode(const FString& Text, bool& bOutValid)
{
    bOutValid = true;
    const FString T = Text.ToLower().Replace(TEXT("_"), TEXT("-"));
    if (T == TEXT("matched")) return ESimArmSceneMode::Matched;
    if (T == TEXT("render-only")) return ESimArmSceneMode::RenderOnly;
    if (T == TEXT("physics-only")) return ESimArmSceneMode::PhysicsOnly;
    bOutValid = false;
    return ESimArmSceneMode::Matched;
}

const TCHAR* AArmRenderBridge::SceneModeName(ESimArmSceneMode Mode)
{
    switch (Mode)
    {
    case ESimArmSceneMode::RenderOnly: return TEXT("render-only");
    case ESimArmSceneMode::PhysicsOnly: return TEXT("physics-only");
    default: return TEXT("matched");
    }
}

void AArmRenderBridge::ParseCommandLine()
{
    const TCHAR* Cmd = FCommandLine::Get();
    FString Text;
    if (FParse::Value(Cmd, TEXT("SceneMode="), Text))
    {
        bool bValid = false;
        SceneMode = ParseSceneMode(Text, bValid);
        if (!bValid)
        {
            UE_LOG(LogArmRender, Error, TEXT("unknown -SceneMode=%s (use matched|render-only|physics-only); using matched"), *Text);
        }
    }
    FParse::Value(Cmd, TEXT("PosePort="), PosePort);
    FParse::Value(Cmd, TEXT("Camera="), CameraTag);
    bNoOverlay = FParse::Param(Cmd, TEXT("NoOverlay"));
    if (FParse::Value(Cmd, TEXT("Dressing="), Text))
    {
        const FString T = Text.ToLower();
        if (T == TEXT("bare"))
        {
            DressingRequested = ESimArmDressing::Bare;
        }
        else if (T != TEXT("sim2real"))
        {
            UE_LOG(LogArmRender, Error, TEXT("unknown -Dressing=%s (use sim2real|bare); using sim2real"), *Text);
        }
    }
    FParse::Value(Cmd, TEXT("ShotDir="), ShotDir);
    FParse::Value(Cmd, TEXT("StatusFile="), StatusFile);
    FParse::Value(Cmd, TEXT("ShotAfter="), ShotAfter);
    FParse::Value(Cmd, TEXT("QuitAfter="), QuitAfter);
    bQuitAfterShots = FParse::Param(Cmd, TEXT("QuitAfterShots"));
    // bShouldStopOnSeparator=false: the default stops at the first comma and kept only one shot time.
    if (FParse::Value(Cmd, TEXT("ShotSimTimes="), Text, /*bShouldStopOnSeparator=*/false))
    {
        TArray<FString> Parts;
        Text.ParseIntoArray(Parts, TEXT(","));
        for (const FString& Part : Parts)
        {
            ShotSimTimes.Add(FCString::Atod(*Part));
        }
        ShotSimTimes.Sort();
    }
    if (!ShotDir.IsEmpty())
    {
        ShotDir = FPaths::ConvertRelativePathToFull(ShotDir);
        IFileManager::Get().MakeDirectory(*ShotDir, true);
        if (StatusFile.IsEmpty())
        {
            StatusFile = ShotDir / TEXT("unreal_status.json");
        }
    }
}

void AArmRenderBridge::BeginPlay()
{
    Super::BeginPlay();
    ParseCommandLine();
    RateWindowStart = FPlatformTime::Seconds();

    if (BuildArm())
    {
        ApplyZeroPose();
    }
    ApplyDressing();  // before BindSceneObjects: physics-only may still delete the (re-dressed) cube
    BindSceneObjects();
    if (CameraTag == TEXT("gripper"))
    {
        SpawnGripperCamera();
    }

    FString Error;
    if (!Receiver.Open(PosePort, Error))
    {
        StartupError = Error;
        UE_LOG(LogArmRender, Error, TEXT("%s"), *Error);
    }
    UE_LOG(LogArmRender, Display,
        TEXT("ArmRenderBridge: mode=%s port=%d links=%d visuals=%d missing_meshes=%d camera=%s dressing=%s props=%d"),
        SceneModeName(SceneMode), PosePort, LinkComponents.Num(), VisualsBuilt, MeshesMissing, *CameraTag,
        DressingActive == ESimArmDressing::Sim2Real ? TEXT("sim2real") : TEXT("bare"), DressingProps);
}

void AArmRenderBridge::EndPlay(const EEndPlayReason::Type Reason)
{
    WriteStatus();
    Receiver.Close();
    Super::EndPlay(Reason);
}

UMaterialInstanceDynamic* AArmRenderBridge::MaterialFor(const FLinearColor& Color)
{
    for (UMaterialInstanceDynamic* M : Materials)
    {
        FLinearColor Existing;
        if (M && M->GetVectorParameterValue(FHashedMaterialParameterInfo(TEXT("Color")), Existing) && Existing.Equals(Color, 1e-3F))
        {
            return M;
        }
    }
    UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, BaseMaterialPath);
    if (Base == nullptr)
    {
        return nullptr;
    }
    UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(Base, this);
    M->SetVectorParameterValue(TEXT("Color"), Color);
    Materials.Add(M);
    return M;
}

bool AArmRenderBridge::BuildArm()
{
    const FString Path = UrdfPath.IsEmpty() ? FPaths::ProjectDir() / TEXT("Robot/so101.urdf") : UrdfPath;
    FString Error;
    if (!Urdf.LoadFromFile(FPaths::ConvertRelativePathToFull(Path), Error))
    {
        StartupError = Error;
        UE_LOG(LogArmRender, Error, TEXT("%s"), *Error);
        return false;
    }

    for (const SimArm::FUrdfLink& Link : Urdf.Links)
    {
        // One movable scene component per URDF link; it receives the packet pose in world space.
        USceneComponent* LinkComp = NewObject<USceneComponent>(this, *FString::Printf(TEXT("Link_%s"), *Link.Name));
        LinkComp->SetMobility(EComponentMobility::Movable);
        LinkComp->SetupAttachment(Root);
        LinkComp->SetUsingAbsoluteLocation(true);
        LinkComp->SetUsingAbsoluteRotation(true);
        LinkComp->RegisterComponent();
        LinkComponents.Add(Link.Name, LinkComp);

        for (int32 Index = 0; Index < Link.Visuals.Num(); ++Index)
        {
            const SimArm::FUrdfVisual& Visual = Link.Visuals[Index];
            const FString MeshPath = FString::Printf(TEXT("%s/%s.%s"), *MeshFolder, *Visual.MeshStem, *Visual.MeshStem);
            UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, *MeshPath);
            if (Mesh == nullptr)
            {
                ++MeshesMissing;
                UE_LOG(LogArmRender, Error, TEXT("missing mesh %s (run `just assets`)"), *MeshPath);
                continue;
            }
            UStaticMeshComponent* MeshComp = NewObject<UStaticMeshComponent>(
                this, *FString::Printf(TEXT("Vis_%s_%d_%s"), *Link.Name, Index, *Visual.MeshStem));
            MeshComp->SetMobility(EComponentMobility::Movable);
            MeshComp->SetStaticMesh(Mesh);
            MeshComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);  // rendering only
            MeshComp->SetupAttachment(LinkComp);
            // URDF visual origin, converted with the same function as the packet poses.
            MeshComp->SetRelativeTransform(SimArm::ToUnreal(Visual.OriginXyz, Visual.OriginRot));
            if (UMaterialInstanceDynamic* Mat = MaterialFor(Visual.Color))
            {
                for (int32 Slot = 0; Slot < FMath::Max(1, MeshComp->GetNumMaterials()); ++Slot)
                {
                    MeshComp->SetMaterial(Slot, Mat);
                }
            }
            MeshComp->RegisterComponent();
            ++VisualsBuilt;
        }
    }
    return true;
}

void AArmRenderBridge::ApplyZeroPose()
{
    for (const auto& Pair : Urdf.ZeroPoseRH())
    {
        if (TObjectPtr<USceneComponent>* Comp = LinkComponents.Find(Pair.Key))
        {
            (*Comp)->SetWorldTransform(SimArm::ToUnreal(Pair.Value.GetLocation(), Pair.Value.GetRotation()));
        }
    }
}

void AArmRenderBridge::ApplyDressing()
{
    // tools/ue_dressing.py put both looks in the level: actors tagged "dressing" (props, desk, HDRI
    // sky, key light, ...) and the bare actors they replace, tagged "bare". Keep one set. The props
    // are Unreal-only: Gazebo never sees them (asset correspondence: purely visual, out of reach, so
    // "deliberately ignored" by the physics side). Robot/dressing_level.json says what was imported.
    TSharedPtr<FJsonObject> Level;
    FString Text;
    if (FFileHelper::LoadFileToString(Text, *(FPaths::ProjectDir() / TEXT("Robot/dressing_level.json"))))
    {
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Level);
    }
    TArray<AActor*> Dressed, Bare;
    for (TActorIterator<AActor> It(GetWorld()); It; ++It)
    {
        if (It->ActorHasTag(TEXT("dressing")))
        {
            Dressed.Add(*It);
        }
        else if (It->ActorHasTag(TEXT("bare")))
        {
            Bare.Add(*It);
        }
    }
    const bool bPresent = Level.IsValid() && Level->GetBoolField(TEXT("present")) && !Dressed.IsEmpty();
    const TArray<TSharedPtr<FJsonValue>>* Missing = nullptr;
    const int32 NumMissing = Level.IsValid() && Level->TryGetArrayField(TEXT("missing"), Missing) ? Missing->Num() : 0;

    if (DressingRequested == ESimArmDressing::Sim2Real && bPresent)
    {
        DressingActive = ESimArmDressing::Sim2Real;
        for (AActor* A : Bare)
        {
            A->Destroy();
        }
        DressingProps = Level->GetArrayField(TEXT("props")).Num();
        bDressingHdri = Level->GetBoolField(TEXT("hdri"));
        // The renderer cube keeps its physics size; only its look changes (tag "dressmat:<material>").
        for (TActorIterator<AActor> It(GetWorld()); It; ++It)
        {
            for (const FName& Tag : It->Tags)
            {
                const FString T = Tag.ToString();
                if (!T.StartsWith(TEXT("dressmat:")))
                {
                    continue;
                }
                if (UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, *T.RightChop(9)))
                {
                    TArray<UStaticMeshComponent*> Comps;
                    It->GetComponents(Comps);
                    for (UStaticMeshComponent* C : Comps)
                    {
                        C->SetMaterial(0, Mat);
                    }
                }
            }
        }
        if (NumMissing > 0)
        {
            DressingNote = FString::Printf(TEXT("%d asset file(s) missing (run 'just props', then 'just assets'); drawing the rest"), NumMissing);
            UE_LOG(LogArmRender, Warning, TEXT("dressing: %s"), *DressingNote);
        }
        return;
    }
    DressingActive = ESimArmDressing::Bare;
    for (AActor* A : Dressed)
    {
        A->Destroy();
    }
    if (DressingRequested == ESimArmDressing::Sim2Real)
    {
        // SPEC fallback: exactly one line, then the bare scene.
        DressingNote = TEXT("assets/props missing (run 'just props', then 'just assets'); using the bare scene");
        UE_LOG(LogArmRender, Warning, TEXT("dressing: %s"), *DressingNote);
    }
}

TSharedPtr<FJsonObject> AArmRenderBridge::LoadSceneJson() const
{
    TSharedPtr<FJsonObject> Scene;
    const FString ScenePath = SceneJsonPath.IsEmpty() ? FPaths::ProjectDir() / TEXT("Robot/scene.json") : SceneJsonPath;
    FString SceneText;
    if (FFileHelper::LoadFileToString(SceneText, *ScenePath))
    {
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(SceneText), Scene);
    }
    return Scene;
}

void AArmRenderBridge::SpawnGripperCamera()
{
    // SPEC `dressing.gripper_camera`: a camera fixed in a URDF link frame. Defaults mirror the SPEC in
    // case scene.json predates it. The camera is a child of the link component, so it rides on the
    // packet poses like the link's meshes do.
    FString Link = TEXT("gripper_link");
    FVector Pos(-0.008, 0.055, 0.0), Fwd(0.0, -0.35, -1.0), Up(0.0, 1.0, 0.0);
    double HfovDeg = 86.0;
    const TSharedPtr<FJsonObject> Scene = LoadSceneJson();
    const TSharedPtr<FJsonObject>* Dressing = nullptr;
    const TSharedPtr<FJsonObject>* Cam = nullptr;
    if (Scene.IsValid() && Scene->TryGetObjectField(TEXT("dressing"), Dressing) &&
        (*Dressing)->TryGetObjectField(TEXT("gripper_camera"), Cam))
    {
        auto Vec = [&](const TCHAR* Key, FVector& Out) {
            const TArray<TSharedPtr<FJsonValue>>* A = nullptr;
            if ((*Cam)->TryGetArrayField(Key, A) && A->Num() == 3)
            {
                Out = FVector((*A)[0]->AsNumber(), (*A)[1]->AsNumber(), (*A)[2]->AsNumber());
            }
        };
        (*Cam)->TryGetStringField(TEXT("link"), Link);
        (*Cam)->TryGetNumberField(TEXT("hfov_deg"), HfovDeg);
        Vec(TEXT("position"), Pos);
        Vec(TEXT("forward"), Fwd);
        Vec(TEXT("up"), Up);
    }
    else
    {
        UE_LOG(LogArmRender, Warning, TEXT("scene.json has no dressing.gripper_camera; using the SPEC defaults"));
    }
    TObjectPtr<USceneComponent>* LinkComp = LinkComponents.Find(Link);
    if (LinkComp == nullptr)
    {
        UE_LOG(LogArmRender, Error, TEXT("gripper camera: link '%s' is not in the URDF"), *Link);
        return;
    }
    // Camera frame in the (right-handed) link frame: x = optical axis, z = image up, y = z x x.
    // An Unreal camera looks along its +X with +Z up, and ToUnreal maps right-handed frames 1:1.
    const FVector X = Fwd.GetSafeNormal();
    const FVector Z = (Up - X * FVector::DotProduct(Up, X)).GetSafeNormal();
    const FVector Y = FVector::CrossProduct(Z, X);
    const FQuat RotRH(FMatrix(X, Y, Z, FVector::ZeroVector));
    ACameraActor* Camera = GetWorld()->SpawnActor<ACameraActor>(ACameraActor::StaticClass(), FTransform::Identity);
    if (Camera == nullptr)
    {
        UE_LOG(LogArmRender, Error, TEXT("gripper camera: spawn failed"));
        return;
    }
    Camera->Tags.Add(FName(TEXT("gripper")));
    Camera->GetRootComponent()->SetMobility(EComponentMobility::Movable);
    Camera->AttachToComponent(*LinkComp, FAttachmentTransformRules::KeepRelativeTransform);
    Camera->SetActorRelativeTransform(SimArm::ToUnreal(Pos, RotRH));
    // Unreal's near plane is global (default 10 cm) and would cut away the jaws and a held cube, all
    // closer than that; the SPEC near plane is 1 cm. Only runs with this camera change it.
    GNearClippingPlane = 1.0f;
    UCameraComponent* Lens = Camera->GetCameraComponent();
    Lens->SetFieldOfView(static_cast<float>(HfovDeg));  // horizontal, like the SPEC number
    Lens->SetConstraintAspectRatio(false);
    UE_LOG(LogArmRender, Display, TEXT("gripper camera on %s at (%.3f, %.3f, %.3f) m, hfov %.1f deg"), *Link, Pos.X, Pos.Y,
        Pos.Z, HfovDeg);
}

void AArmRenderBridge::BindSceneObjects()
{
    // Objects are matched by actor tag "linkpose:<name>". What the level contains is the
    // renderer's own scene; the scene mode decides what happens to the cube.
    const TSharedPtr<FJsonObject> Scene = LoadSceneJson();
    const FString ScenePath = SceneJsonPath.IsEmpty() ? FPaths::ProjectDir() / TEXT("Robot/scene.json") : SceneJsonPath;
    FString CubeName = TEXT("cube");
    FVector CubeStartP(0.20, 0.10, 0.015);
    FQuat CubeStartQ = FQuat::Identity;
    const TSharedPtr<FJsonObject>* Cube = nullptr;
    const TSharedPtr<FJsonObject>* Start = nullptr;
    if (Scene.IsValid() && Scene->TryGetObjectField(TEXT("cube"), Cube))
    {
        (*Cube)->TryGetStringField(TEXT("name"), CubeName);
        if ((*Cube)->TryGetObjectField(TEXT("start"), Start))
        {
            ReadScenePose(*Start, CubeStartP, CubeStartQ);
        }
    }
    else
    {
        UE_LOG(LogArmRender, Warning, TEXT("no %s; using built-in cube start pose"), *ScenePath);
    }

    for (TActorIterator<AActor> It(GetWorld()); It; ++It)
    {
        AActor* Actor = *It;
        for (const FName& Tag : Actor->Tags)
        {
            const FString TagText = Tag.ToString();
            if (!TagText.StartsWith(ObjectTagPrefix))
            {
                continue;
            }
            const FString Name = TagText.RightChop(FCString::Strlen(ObjectTagPrefix));
            if (Name == CubeName && SceneMode == ESimArmSceneMode::PhysicsOnly)
            {
                // "touchable but not visible": the renderer's scene has no cube at all.
                UE_LOG(LogArmRender, Display, TEXT("physics-only: removing renderer cube actor %s"), *Actor->GetName());
                Actor->Destroy();
                break;
            }
            if (Name == CubeName && SceneMode == ESimArmSceneMode::RenderOnly)
            {
                // "visible but not touchable": a static cube of our own; the packet cube is ignored.
                const FTransform T = SimArm::ToUnreal(CubeStartP, CubeStartQ);
                Actor->SetActorLocationAndRotation(T.GetLocation(), T.GetRotation());
                UE_LOG(LogArmRender, Display, TEXT("render-only: renderer cube is static at the scene.yaml start pose"));
                break;
            }
            Actor->SetActorEnableCollision(false);
            ObjectActors.Add(Name, Actor);
        }
    }
}

void AArmRenderBridge::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    // Real wall clock since the first tick. Not DeltaSeconds: the first tick's delta includes the whole
    // map load / shader warm-up hitch (minutes on a cold cache), which made -QuitAfter fire early.
    const double WallNow = FPlatformTime::Seconds();
    if (FirstTickWallTime < 0.0)
    {
        FirstTickWallTime = WallNow;
    }
    ElapsedWall = WallNow - FirstTickWallTime;
    UpdateViewTarget();

    FString Json;
    int32 Read = 0;
    if (Receiver.Drain(Json, Read))
    {
        DatagramsRead += Read;
        SimArm::FLinkPosePacket Packet;
        FString Error;
        if (!SimArm::FLinkPosePacket::Parse(Json, Packet, Error))
        {
            UE_LOG(LogArmRender, Warning, TEXT("dropped datagram: %s"), *Error);
        }
        else if (Packet.Schema != TEXT("link-pose-v1"))
        {
            // SPEC: ignore unknown schemas loudly.
            if (BadSchemaPackets++ % 120 == 0)
            {
                UE_LOG(LogArmRender, Error, TEXT("ignoring packet with schema '%s' (expected link-pose-v1)"), *Packet.Schema);
            }
        }
        else
        {
            ApplyPacket(Packet);
        }
    }

    const double Now = FPlatformTime::Seconds();
    if (Now - RateWindowStart >= 1.0)
    {
        PacketRateHz = RateWindowCount / (Now - RateWindowStart);
        RateWindowCount = 0;
        RateWindowStart = Now;
    }
    UpdateScreenshots(DeltaSeconds);
}

void AArmRenderBridge::ApplyPacket(const SimArm::FLinkPosePacket& Packet)
{
    for (const auto& Pair : Packet.Links)
    {
        TObjectPtr<USceneComponent>* Comp = LinkComponents.Find(Pair.Key);
        if (Comp == nullptr)
        {
            if (!LinksUnknown.Contains(Pair.Key))
            {
                LinksUnknown.Add(Pair.Key);
                UE_LOG(LogArmRender, Warning, TEXT("packet link '%s' is not in the URDF; ignored"), *Pair.Key);
            }
            continue;
        }
        (*Comp)->SetWorldTransform(SimArm::ToUnreal(Pair.Value.P, Pair.Value.Q));
        LinksSeen.Add(Pair.Key);
    }
    for (const auto& Pair : Packet.Objects)
    {
        if (SceneMode == ESimArmSceneMode::Matched && Pair.Key.StartsWith(TEXT("wall_")) &&
            !ObjectActors.Contains(Pair.Key))
        {
            AActor* Cube = ObjectActors.FindRef(TEXT("cube")).Get();
            if (Cube)
            {
                FActorSpawnParameters Params;
                Params.Template = Cube;
                if (AActor* Block = GetWorld()->SpawnActor<AActor>(Cube->GetClass(), Cube->GetActorTransform(), Params))
                {
                    Block->SetActorScale3D(Cube->GetActorScale3D());
                    ObjectActors.Add(Pair.Key, Block);
                }
            }
        }
        const TWeakObjectPtr<AActor>* Actor = ObjectActors.Find(Pair.Key);
        if (Actor == nullptr || !Actor->IsValid())
        {
            if (!ObjectsNotDrawn.Contains(Pair.Key))
            {
                ObjectsNotDrawn.Add(Pair.Key);
                UE_LOG(LogArmRender, Display,
                    TEXT("packet object '%s' has no matching actor (tag %s%s) in this level: not drawn (mode %s)"),
                    *Pair.Key, ObjectTagPrefix, *Pair.Key, SceneModeName(SceneMode));
            }
            continue;
        }
        const FTransform T = SimArm::ToUnreal(Pair.Value.P, Pair.Value.Q);
        (*Actor)->SetActorLocationAndRotation(T.GetLocation(), T.GetRotation());
        ObjectsDrawn.Add(Pair.Key);
    }
    PrevSimTime = PacketsApplied > 0 ? LastSimTime : TNumericLimits<double>::Max();
    bShotCrossingPending = true;
    LastSource = Packet.Source;
    LastSeq = Packet.Seq;
    LastSimTime = Packet.SimTime;
    LastPacketWallTime = FPlatformTime::Seconds();
    ++PacketsApplied;
    ++RateWindowCount;
}

void AArmRenderBridge::UpdateViewTarget()
{
    // Re-assert for the first frames: the game mode may set its own view target on spawn.
    if (ViewTargetFrames > 30)
    {
        return;
    }
    ++ViewTargetFrames;
    APlayerController* PC = GetWorld()->GetFirstPlayerController();
    if (PC == nullptr)
    {
        return;
    }
    ACameraActor* Fallback = nullptr;
    for (TActorIterator<ACameraActor> It(GetWorld()); It; ++It)
    {
        if (It->ActorHasTag(FName(*CameraTag)))
        {
            Fallback = *It;
            break;
        }
        if (Fallback == nullptr)
        {
            Fallback = *It;
        }
    }
    if (Fallback != nullptr && PC->GetViewTarget() != Fallback)
    {
        PC->bAutoManageActiveCameraTarget = false;
        PC->SetViewTarget(Fallback);
    }
}

void AArmRenderBridge::RequestShot(const FString& Label)
{
    if (ShotDir.IsEmpty())
    {
        return;
    }
    const FString File = ShotDir / FString::Printf(TEXT("unreal_%s_%s.png"), SceneModeName(SceneMode), *Label);
    FScreenshotRequest::RequestScreenshot(File, /*bShowUI=*/true, /*bAddFilenameSuffix=*/false);
    ShotsTaken.Add(File);
    UE_LOG(LogArmRender, Display, TEXT("screenshot requested: %s (seq %lld, sim_time %.3f)"), *File, LastSeq, LastSimTime);
    WriteStatus();
}

void AArmRenderBridge::UpdateScreenshots(float DeltaSeconds)
{
    // Shots keyed to physics time, so different engines/renderers can be compared frame by frame.
    // A shot fires only when sim_time crosses its value between two applied packets; if the renderer
    // joined a looping sender mid-run it simply waits for the next pass.
    if (bShotCrossingPending)
    {
        bShotCrossingPending = false;
        // Dense shot lists (video frames) can cross several values within one rendered frame: take one
        // shot, labelled with the last value crossed, and skip the rest so later shots are not blocked.
        // The video stitcher fills such gaps by repeating the previous frame.
        int32 Crossed = INDEX_NONE;
        while (NextShotIndex < ShotSimTimes.Num() && PrevSimTime < ShotSimTimes[NextShotIndex] &&
               LastSimTime >= ShotSimTimes[NextShotIndex])
        {
            Crossed = NextShotIndex++;
        }
        if (Crossed != INDEX_NONE)
        {
            RequestShot(FString::Printf(TEXT("t%05.2f"), ShotSimTimes[Crossed]));
        }
    }
    if (ShotAfter >= 0.0 && !bShotAfterDone && ElapsedWall >= ShotAfter)
    {
        bShotAfterDone = true;
        RequestShot(FString::Printf(TEXT("after%.0fs"), ShotAfter));
    }
    const bool bAllShotsDone = NextShotIndex >= ShotSimTimes.Num() && (ShotAfter < 0.0 || bShotAfterDone);
    if (bQuitAfterShots && bAllShotsDone && !ShotsTaken.IsEmpty() && QuitAtWallTime < 0.0)
    {
        QuitAtWallTime = ElapsedWall + 1.5;  // let the last screenshot be written
    }
    if (QuitAfter > 0.0 && ElapsedWall >= QuitAfter && QuitAtWallTime < 0.0)
    {
        QuitAtWallTime = ElapsedWall;
    }
    if (QuitAtWallTime >= 0.0 && ElapsedWall >= QuitAtWallTime)
    {
        QuitAtWallTime = TNumericLimits<double>::Max();
        WriteStatus();
        UE_LOG(LogArmRender, Display, TEXT("quitting (shots=%d packets=%lld)"), ShotsTaken.Num(), PacketsApplied);
        FPlatformMisc::RequestExit(false, TEXT("ArmRenderBridge"));
    }
}

void AArmRenderBridge::GetOverlayLines(TArray<FString>& OutLines) const
{
    const double Age = LastPacketWallTime < 0.0 ? -1.0 : FPlatformTime::Seconds() - LastPacketWallTime;
    OutLines.Add(TEXT("Unreal 5.8 = renderer only   |   physics = external, via link-pose-v1 UDP"));
    OutLines.Add(FString::Printf(TEXT("source: %s   seq: %lld   sim_time: %.3f s"), *LastSource, LastSeq, LastSimTime));
    OutLines.Add(FString::Printf(TEXT("udp:%d   %.0f pkt/s   last packet %s"), PosePort, PacketRateHz,
        Age < 0.0 ? TEXT("never") : *FString::Printf(TEXT("%.2f s ago"), Age)));
    const TCHAR* ModeText = SceneMode == ESimArmSceneMode::RenderOnly ? TEXT("cube only in Unreal (visible, not touchable)")
                          : SceneMode == ESimArmSceneMode::PhysicsOnly ? TEXT("cube only in physics (touchable, not visible)")
                          : TEXT("cube in both, driven by packets");
    OutLines.Add(FString::Printf(TEXT("scene mode: %s - %s"), SceneModeName(SceneMode), ModeText));
    if (DressingActive == ESimArmDressing::Sim2Real)
    {
        OutLines.Add(FString::Printf(TEXT("dressing: sim2real - %d props%s, Unreal-only (Gazebo never sees them)"),
            DressingProps, bDressingHdri ? TEXT(" + HDRI") : TEXT("")));
        OutLines.Add(TEXT("  asset correspondence: purely visual, out of reach -> deliberately ignored by physics"));
    }
    else
    {
        OutLines.Add(DressingNote.IsEmpty() ? FString(TEXT("dressing: bare")) : FString::Printf(TEXT("dressing: bare - %s"), *DressingNote));
    }
    if (!StartupError.IsEmpty())
    {
        OutLines.Add(FString::Printf(TEXT("ERROR: %s"), *StartupError));
    }
    if (MeshesMissing > 0)
    {
        OutLines.Add(FString::Printf(TEXT("ERROR: %d meshes missing (run just assets)"), MeshesMissing));
    }
}

void AArmRenderBridge::WriteStatus() const
{
    if (StatusFile.IsEmpty())
    {
        return;
    }
    const TSharedRef<FJsonObject> Status = MakeShared<FJsonObject>();
    auto Strings = [](const auto& Container)
    {
        TArray<TSharedPtr<FJsonValue>> Out;
        for (const FString& S : Container)
        {
            Out.Add(MakeShared<FJsonValueString>(S));
        }
        return Out;
    };
    TArray<FString> LinkNames;
    LinkComponents.GetKeys(LinkNames);
    Status->SetStringField(TEXT("scene_mode"), SceneModeName(SceneMode));
    Status->SetNumberField(TEXT("pose_port"), PosePort);
    Status->SetStringField(TEXT("camera"), CameraTag);
    Status->SetStringField(TEXT("dressing_requested"), DressingRequested == ESimArmDressing::Sim2Real ? TEXT("sim2real") : TEXT("bare"));
    Status->SetStringField(TEXT("dressing"), DressingActive == ESimArmDressing::Sim2Real ? TEXT("sim2real") : TEXT("bare"));
    Status->SetNumberField(TEXT("dressing_props"), DressingProps);
    Status->SetBoolField(TEXT("dressing_hdri"), bDressingHdri);
    Status->SetStringField(TEXT("dressing_note"), DressingNote);
    Status->SetStringField(TEXT("startup_error"), StartupError);
    Status->SetNumberField(TEXT("visuals_built"), VisualsBuilt);
    Status->SetNumberField(TEXT("meshes_missing"), MeshesMissing);
    Status->SetArrayField(TEXT("urdf_links"), Strings(LinkNames));
    Status->SetNumberField(TEXT("datagrams_read"), static_cast<double>(DatagramsRead));
    Status->SetNumberField(TEXT("packets_applied"), static_cast<double>(PacketsApplied));
    Status->SetNumberField(TEXT("bad_schema_packets"), static_cast<double>(BadSchemaPackets));
    Status->SetStringField(TEXT("last_source"), LastSource);
    Status->SetNumberField(TEXT("last_seq"), static_cast<double>(LastSeq));
    Status->SetNumberField(TEXT("last_sim_time"), LastSimTime);
    Status->SetArrayField(TEXT("links_seen"), Strings(LinksSeen));
    Status->SetArrayField(TEXT("links_unknown"), Strings(LinksUnknown));
    Status->SetArrayField(TEXT("objects_drawn"), Strings(ObjectsDrawn));
    Status->SetArrayField(TEXT("objects_not_drawn"), Strings(ObjectsNotDrawn));
    Status->SetArrayField(TEXT("screenshots"), Strings(ShotsTaken));
    FString Out;
    const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Out);
    FJsonSerializer::Serialize(Status, Writer);
    FFileHelper::SaveStringToFile(Out, *StatusFile);
}
