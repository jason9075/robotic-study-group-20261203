#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "LinkPose.h"
#include "ArmRenderBridge.generated.h"

class UMaterialInstanceDynamic;
class UStaticMesh;
class FJsonObject;

/** Which side owns the cube (SPEC "The asset-correspondence demo (04)"). */
UENUM()
enum class ESimArmSceneMode : uint8
{
    Matched,      // cube in physics AND here: its pose comes from the packets
    RenderOnly,   // cube only here: static at scene.yaml start pose, packet cube ignored
    PhysicsOnly,  // cube only in physics: no cube actor here, packet cube has nothing to draw on
};

/** Render-side set dressing (SPEC "Dressing (sim2real)"); never touches the physics. */
UENUM()
enum class ESimArmDressing : uint8
{
    Sim2Real,  // props + oak desk + HDRI + painted cube, if `just assets` imported them (default)
    Bare,      // the plain stage: grey table, template sky, debug-red cube
};

/**
 * Pure renderer for an arm whose physics runs elsewhere (Gazebo, MuJoCo, ...).
 *
 * Every frame: drain UDP (newest datagram wins) -> parse link-pose-v1 -> for each URDF link, set
 * that link's scene component to SimArm::ToUnreal(p, q). Each link component carries one static
 * mesh child per URDF <visual>, offset by the URDF visual origin (also through ToUnreal). Objects in
 * the packet are drawn only if the level has an actor tagged with the object's name.
 * Unreal never simulates anything here: no physics bodies, no collision.
 *
 * Launch arguments: -SceneMode=matched|render-only|physics-only  -PosePort=15700
 *   -Camera=overview|closeup|real|gripper  -Dressing=sim2real|bare  -NoOverlay  -ShotDir=DIR  -ShotSimTimes=1,4.5,...  -ShotAfter=SEC
 *   -QuitAfter=SEC  -QuitAfterShots  -StatusFile=PATH
 */
UCLASS()
class SIMARM_API AArmRenderBridge : public AActor
{
    GENERATED_BODY()

public:
    AArmRenderBridge();
    virtual void Tick(float DeltaSeconds) override;

    /** Lines for the on-screen overlay (drawn by ASimArmHUD). */
    void GetOverlayLines(TArray<FString>& OutLines) const;

    static ESimArmSceneMode ParseSceneMode(const FString& Text, bool& bOutValid);
    static const TCHAR* SceneModeName(ESimArmSceneMode Mode);

    /** -NoOverlay: draw no HUD text (clean "photo" frames). */
    bool ShowOverlay() const { return !bNoOverlay; }

    UPROPERTY(EditAnywhere, Category = "LinkPose")
    int32 PosePort = 15700;

    /** Folder holding SM meshes named after the STL stems (made by tools/ue_import_assets.py). */
    UPROPERTY(EditAnywhere, Category = "LinkPose")
    FString MeshFolder = TEXT("/Game/SO101/Meshes");

    /** Empty = <ProjectDir>/Robot/so101.urdf (a copy made by tools/stl_to_gltf.py). */
    UPROPERTY(EditAnywhere, Category = "LinkPose")
    FString UrdfPath;

    /** Empty = <ProjectDir>/Robot/scene.json (common/scene.yaml as JSON). */
    UPROPERTY(EditAnywhere, Category = "LinkPose")
    FString SceneJsonPath;

protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    void ParseCommandLine();
    bool BuildArm();
    void ApplyZeroPose();
    void ApplyDressing();
    void BindSceneObjects();
    void SpawnGripperCamera();
    TSharedPtr<FJsonObject> LoadSceneJson() const;
    void ApplyPacket(const SimArm::FLinkPosePacket& Packet);
    void UpdateViewTarget();
    void UpdateScreenshots(float DeltaSeconds);
    void RequestShot(const FString& Label);
    void WriteStatus() const;
    UMaterialInstanceDynamic* MaterialFor(const FLinearColor& Color);

    UPROPERTY(VisibleAnywhere)
    TObjectPtr<USceneComponent> Root;

    UPROPERTY(Transient)
    TMap<FString, TObjectPtr<USceneComponent>> LinkComponents;

    UPROPERTY(Transient)
    TArray<TObjectPtr<UMaterialInstanceDynamic>> Materials;

    /** packet object name -> actor in this level that represents it */
    TMap<FString, TWeakObjectPtr<AActor>> ObjectActors;

    SimArm::FUrdfModel Urdf;
    SimArm::FLinkPoseReceiver Receiver;
    ESimArmSceneMode SceneMode = ESimArmSceneMode::Matched;
    FString CameraTag = TEXT("overview");
    bool bNoOverlay = false;

    // dressing (what was requested, what the level could give)
    ESimArmDressing DressingRequested = ESimArmDressing::Sim2Real;
    ESimArmDressing DressingActive = ESimArmDressing::Bare;
    int32 DressingProps = 0;
    bool bDressingHdri = false;
    FString DressingNote;

    // overlay / status
    FString LastSource = TEXT("-");
    int64 LastSeq = -1;
    double LastSimTime = 0.0;
    int64 PacketsApplied = 0;
    int64 DatagramsRead = 0;
    int64 BadSchemaPackets = 0;
    double LastPacketWallTime = -1.0;
    double PacketRateHz = 0.0;
    int32 RateWindowCount = 0;
    double RateWindowStart = 0.0;
    TSet<FString> LinksSeen;
    TSet<FString> LinksUnknown;
    TSet<FString> ObjectsDrawn;
    TSet<FString> ObjectsNotDrawn;
    FString StartupError;
    int32 MeshesMissing = 0;
    int32 VisualsBuilt = 0;

    // screenshots
    FString ShotDir;
    TArray<double> ShotSimTimes;
    int32 NextShotIndex = 0;
    double PrevSimTime = TNumericLimits<double>::Max();
    bool bShotCrossingPending = false;
    double ShotAfter = -1.0;
    double QuitAfter = -1.0;
    bool bQuitAfterShots = false;
    bool bShotAfterDone = false;
    double QuitAtWallTime = -1.0;
    TArray<FString> ShotsTaken;
    FString StatusFile;
    int32 ViewTargetFrames = 0;
    double ElapsedWall = 0.0;
    double FirstTickWallTime = -1.0;
};
