#include "LinkPoseProbeCommandlet.h"

#include "Dom/JsonObject.h"
#include "Camera/CameraActor.h"
#include "Engine/Level.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "ArmRenderBridge.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "LinkPose.h"
#include "Math/RandomStream.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

DEFINE_LOG_CATEGORY_STATIC(LogLinkPoseProbe, Display, All);

namespace
{
FVector Mirror100(const FVector& V)
{
    return FVector(100.0 * V.X, -100.0 * V.Y, 100.0 * V.Z);
}

struct FChecks
{
    int32 Passed = 0;
    int32 Failed = 0;
    TArray<TSharedPtr<FJsonValue>> Lines;

    void Check(bool bOk, const FString& What)
    {
        (bOk ? Passed : Failed)++;
        const FString Line = FString::Printf(TEXT("%s %s"), bOk ? TEXT("PASS") : TEXT("FAIL"), *What);
        UE_LOG(LogLinkPoseProbe, Display, TEXT("%s"), *Line);
        Lines.Add(MakeShared<FJsonValueString>(Line));
    }
};

FTransform RandomTransform(FRandomStream& R)
{
    const FVector Axis = R.GetUnitVector();
    const FQuat Q(Axis, R.FRandRange(-UE_DOUBLE_PI, UE_DOUBLE_PI));
    return FTransform(Q, FVector(R.FRandRange(-0.5, 0.5), R.FRandRange(-0.5, 0.5), R.FRandRange(0, 0.5)));
}

void SelfTest(FChecks& C, const SimArm::FUrdfModel* Urdf, const FString& MeshFolder)
{
    using SimArm::ToUnreal;
    // 1. positions: metres -> cm, Y flipped
    const FTransform P = ToUnreal(FVector(0.2, 0.1, 0.015), FQuat::Identity);
    C.Check(P.GetLocation().Equals(FVector(20, -10, 1.5), 1e-9), TEXT("p (0.2, 0.1, 0.015) m -> (20, -10, 1.5) cm"));

    // 2. +90 deg about +Z in the right-handed world turns +X into +Y (physics). In Unreal the same
    //    physical direction (+Y physics) is -Y Unreal, so the converted rotation must map +X -> -Y.
    const FQuat Yaw90 = SimArm::QuatFromWxyz(FMath::Cos(UE_DOUBLE_PI / 4), 0, 0, FMath::Sin(UE_DOUBLE_PI / 4));
    const FVector Xturned = ToUnreal(FVector::ZeroVector, Yaw90).TransformVectorNoScale(FVector(1, 0, 0));
    C.Check(Xturned.Equals(FVector(0, -1, 0), 1e-9), TEXT("RH yaw +90: +X -> physics +Y == Unreal -Y"));

    // 3. same for a pitch: +90 about +Y (RH) turns +Z into +X; +Y axis maps to -Y in Unreal.
    const FQuat Pitch90 = SimArm::QuatFromWxyz(FMath::Cos(UE_DOUBLE_PI / 4), 0, FMath::Sin(UE_DOUBLE_PI / 4), 0);
    const FVector Zturned = ToUnreal(FVector::ZeroVector, Pitch90).TransformVectorNoScale(FVector(0, 0, 1));
    C.Check(Zturned.Equals(FVector(1, 0, 0), 1e-9), TEXT("RH pitch +90: +Z -> +X in both frames"));

    // 4. URDF rpy order (fixed X, Y, Z) against the closed form for rpy = (pi/2, 0, pi/2)
    const FQuat Rpy = SimArm::QuatFromUrdfRpy(UE_DOUBLE_PI / 2, 0, UE_DOUBLE_PI / 2);
    C.Check(Rpy.RotateVector(FVector(0, 0, 1)).Equals(FVector(1, 0, 0), 1e-9) &&
                Rpy.RotateVector(FVector(1, 0, 0)).Equals(FVector(0, 1, 0), 1e-9),
        TEXT("URDF rpy (pi/2, 0, pi/2): z -> x, x -> y"));

    // 5. composition identity: convert-then-compose == compose-then-convert, and points follow.
    FRandomStream R(20261203);
    double WorstT = 0.0;
    double WorstP = 0.0;
    for (int32 i = 0; i < 1000; ++i)
    {
        const FTransform A = RandomTransform(R);  // e.g. link in world
        const FTransform B = RandomTransform(R);  // e.g. visual origin in link ("B then A")
        const FTransform AB = B * A;              // UE order: apply B, then A
        const FTransform Lhs = ToUnreal(AB.GetLocation(), AB.GetRotation());
        const FTransform Rhs = ToUnreal(B.GetLocation(), B.GetRotation()) * ToUnreal(A.GetLocation(), A.GetRotation());
        WorstT = FMath::Max(WorstT, (Lhs.GetLocation() - Rhs.GetLocation()).Size());
        const FQuat Ql = Lhs.GetRotation();
        const FQuat Qr = Rhs.GetRotation();
        WorstT = FMath::Max(WorstT, FMath::Min((Ql - Qr).Size(), (Ql + Qr).Size()));  // q and -q are the same rotation
        const FVector V(R.FRandRange(-0.1, 0.1), R.FRandRange(-0.1, 0.1), R.FRandRange(-0.1, 0.1));
        const FVector WorldRH = AB.TransformPosition(V);
        const FVector WorldUE = Rhs.TransformPosition(Mirror100(V));  // what the GPU will draw
        WorstP = FMath::Max(WorstP, (Mirror100(WorldRH) - WorldUE).Size());
    }
    C.Check(WorstT < 1e-6, FString::Printf(TEXT("ToUnreal(B*A) == ToUnreal(B)*ToUnreal(A) over 1000 random pairs (worst |dp| cm / |dq| %.2e)"), WorstT));
    C.Check(WorstP < 1e-6, FString::Printf(TEXT("mesh vertex through link*visual lands on the mirrored physics point (worst %.2e cm)"), WorstP));

    if (Urdf != nullptr)
    {
        int32 Visuals = 0;
        int32 Loaded = 0;
        for (const SimArm::FUrdfLink& L : Urdf->Links)
        {
            for (const SimArm::FUrdfVisual& V : L.Visuals)
            {
                ++Visuals;
                const FString Path = FString::Printf(TEXT("%s/%s.%s"), *MeshFolder, *V.MeshStem, *V.MeshStem);
                if (LoadObject<UStaticMesh>(nullptr, *Path) != nullptr)
                {
                    ++Loaded;
                }
                else
                {
                    UE_LOG(LogLinkPoseProbe, Warning, TEXT("cannot load %s"), *Path);
                }
            }
        }
        C.Check(Urdf->Links.Num() == 8, FString::Printf(TEXT("URDF has 8 links (got %d)"), Urdf->Links.Num()));
        C.Check(Visuals == 17, FString::Printf(TEXT("URDF has 17 mesh visuals (got %d)"), Visuals));
        C.Check(Loaded == Visuals, FString::Printf(TEXT("all visual meshes load from %s (%d/%d)"), *MeshFolder, Loaded, Visuals));
    }

    // The level the renderer opens: one bridge, a cube tagged linkpose:cube, both cameras.
    UWorld* World = LoadObject<UWorld>(nullptr, TEXT("/Game/SimArm/Maps/ArmStage.ArmStage"));
    C.Check(World != nullptr && World->PersistentLevel != nullptr, TEXT("level /Game/SimArm/Maps/ArmStage loads"));
    if (World != nullptr && World->PersistentLevel != nullptr)
    {
        int32 Bridges = 0;
        int32 Cubes = 0;
        TSet<FString> CamTags;
        for (AActor* Actor : World->PersistentLevel->Actors)
        {
            if (Actor == nullptr) continue;
            Bridges += Actor->IsA<AArmRenderBridge>() ? 1 : 0;
            Cubes += Actor->ActorHasTag(TEXT("linkpose:cube")) ? 1 : 0;
            if (Actor->IsA<ACameraActor>())
            {
                for (const FName& Tag : Actor->Tags) CamTags.Add(Tag.ToString());
            }
        }
        C.Check(Bridges == 1, FString::Printf(TEXT("level has exactly one ArmRenderBridge (%d)"), Bridges));
        C.Check(Cubes == 1, FString::Printf(TEXT("level has one actor tagged linkpose:cube (%d)"), Cubes));
        C.Check(CamTags.Contains(TEXT("overview")) && CamTags.Contains(TEXT("closeup")), TEXT("level has cameras tagged overview and closeup"));
    }
}

void CheckRecording(FChecks& C, const SimArm::FUrdfModel* Urdf, const FString& Path, const TSharedRef<FJsonObject>& Report)
{
    TArray<FString> Lines;
    if (!FFileHelper::LoadFileToStringArray(Lines, *Path))
    {
        C.Check(false, FString::Printf(TEXT("read recording %s"), *Path));
        return;
    }
    int32 Good = 0;
    int32 BadSchema = 0;
    int32 MissingLinks = 0;
    TSet<FString> Unknown;
    SimArm::FLinkPosePacket First;
    SimArm::FLinkPosePacket Last;
    for (const FString& Line : Lines)
    {
        if (Line.TrimStartAndEnd().IsEmpty())
        {
            continue;
        }
        SimArm::FLinkPosePacket P;
        FString Error;
        if (!SimArm::FLinkPosePacket::Parse(Line, P, Error) || P.Schema != TEXT("link-pose-v1"))
        {
            ++BadSchema;
            continue;
        }
        if (Urdf != nullptr)
        {
            for (const SimArm::FUrdfLink& L : Urdf->Links)
            {
                MissingLinks += P.Links.Contains(L.Name) ? 0 : 1;
            }
            for (const auto& Pair : P.Links)
            {
                if (Urdf->FindLink(Pair.Key) == nullptr)
                {
                    Unknown.Add(Pair.Key);
                }
            }
        }
        if (Good == 0)
        {
            First = P;
        }
        Last = P;
        ++Good;
    }
    C.Check(Good > 0 && BadSchema == 0, FString::Printf(TEXT("recording: %d link-pose-v1 packets, %d rejected"), Good, BadSchema));
    C.Check(MissingLinks == 0 && Unknown.IsEmpty(),
        FString::Printf(TEXT("recording: every packet names exactly the URDF links (missing %d, unknown %d)"), MissingLinks, Unknown.Num()));
    if (const SimArm::FLinkPosePose* Cube = Last.Objects.Find(TEXT("cube")))
    {
        const FTransform T = SimArm::ToUnreal(Cube->P, Cube->Q);
        UE_LOG(LogLinkPoseProbe, Display, TEXT("last cube: physics (%.4f, %.4f, %.4f) m -> Unreal (%.2f, %.2f, %.2f) cm"),
            Cube->P.X, Cube->P.Y, Cube->P.Z, T.GetLocation().X, T.GetLocation().Y, T.GetLocation().Z);
        Report->SetStringField(TEXT("last_cube_unreal_cm"), T.GetLocation().ToString());
    }
    Report->SetNumberField(TEXT("recording_packets"), Good);
    Report->SetNumberField(TEXT("recording_sim_time_end"), Last.SimTime);
    Report->SetStringField(TEXT("recording_source"), First.Source);
}

void Listen(FChecks& C, int32 Port, double Seconds, const SimArm::FUrdfModel* Urdf, const TSharedRef<FJsonObject>& Report)
{
    SimArm::FLinkPoseReceiver Receiver;
    FString Error;
    if (!Receiver.Open(Port, Error))
    {
        C.Check(false, Error);
        return;
    }
    int64 Datagrams = 0;
    int64 Applied = 0;
    int64 Frames = 0;
    int64 FirstSeq = -1;
    int64 LastSeq = -1;
    double LastSim = 0.0;
    FString Source;
    TSet<FString> Links;
    TSet<FString> Objects;
    const double End = FPlatformTime::Seconds() + Seconds;
    while (FPlatformTime::Seconds() < End)
    {
        FString Json;
        int32 Read = 0;
        ++Frames;
        if (Receiver.Drain(Json, Read))
        {
            Datagrams += Read;
            SimArm::FLinkPosePacket P;
            if (SimArm::FLinkPosePacket::Parse(Json, P, Error) && P.Schema == TEXT("link-pose-v1"))
            {
                ++Applied;
                FirstSeq = FirstSeq < 0 ? P.Seq : FirstSeq;
                LastSeq = P.Seq;
                LastSim = P.SimTime;
                Source = P.Source;
                for (const auto& Pair : P.Links) Links.Add(Pair.Key);
                for (const auto& Pair : P.Objects) Objects.Add(Pair.Key);
            }
        }
        FPlatformProcess::Sleep(1.0F / 60.0F);  // a 60 fps render loop
    }
    UE_LOG(LogLinkPoseProbe, Display,
        TEXT("listen udp:%d %.1fs: %lld datagrams, %lld applied (newest-wins over %lld frames), seq %lld..%lld, sim_time %.3f, source %s"),
        Port, Seconds, Datagrams, Applied, Frames, FirstSeq, LastSeq, LastSim, *Source);
    C.Check(Applied > 0, FString::Printf(TEXT("received link-pose-v1 on udp:%d (%lld datagrams, %lld applied)"), Port, Datagrams, Applied));
    if (Urdf != nullptr && Applied > 0)
    {
        int32 Matched = 0;
        for (const FString& L : Links)
        {
            Matched += Urdf->FindLink(L) ? 1 : 0;
        }
        C.Check(Matched == Urdf->Links.Num(), FString::Printf(TEXT("live packets cover all %d URDF links (%d)"), Urdf->Links.Num(), Matched));
    }
    Report->SetNumberField(TEXT("listen_datagrams"), static_cast<double>(Datagrams));
    Report->SetNumberField(TEXT("listen_applied"), static_cast<double>(Applied));
    Report->SetNumberField(TEXT("listen_last_seq"), static_cast<double>(LastSeq));
    Report->SetNumberField(TEXT("listen_last_sim_time"), LastSim);
    Report->SetStringField(TEXT("listen_source"), Source);
    TArray<TSharedPtr<FJsonValue>> ObjArr;
    for (const FString& O : Objects) ObjArr.Add(MakeShared<FJsonValueString>(O));
    Report->SetArrayField(TEXT("listen_objects"), ObjArr);
}
}  // namespace

ULinkPoseProbeCommandlet::ULinkPoseProbeCommandlet()
{
    IsClient = false;
    IsServer = false;
    IsEditor = true;
    LogToConsole = true;
}

int32 ULinkPoseProbeCommandlet::Main(const FString& Params)
{
    const TCHAR* Cmd = *Params;
    FChecks C;
    const TSharedRef<FJsonObject> Report = MakeShared<FJsonObject>();

    FString UrdfPath = FPaths::ProjectDir() / TEXT("Robot/so101.urdf");
    FParse::Value(Cmd, TEXT("Urdf="), UrdfPath);
    FString MeshFolder = TEXT("/Game/SO101/Meshes");
    FParse::Value(Cmd, TEXT("MeshFolder="), MeshFolder);
    SimArm::FUrdfModel Urdf;
    FString Error;
    UrdfPath = FPaths::ConvertRelativePathToFull(UrdfPath);
    const bool bUrdf = Urdf.LoadFromFile(UrdfPath, Error);
    C.Check(bUrdf, FString::Printf(TEXT("parse URDF %s %s"), *UrdfPath, *Error));

    if (FParse::Param(Cmd, TEXT("SelfTest")))
    {
        SelfTest(C, bUrdf ? &Urdf : nullptr, MeshFolder);
    }
    FString Recording;
    if (FParse::Value(Cmd, TEXT("Recording="), Recording))
    {
        CheckRecording(C, bUrdf ? &Urdf : nullptr, Recording, Report);
    }
    double ListenSeconds = 0.0;
    if (FParse::Value(Cmd, TEXT("Listen="), ListenSeconds) && ListenSeconds > 0.0)
    {
        int32 Port = 15700;
        FParse::Value(Cmd, TEXT("PosePort="), Port);
        Listen(C, Port, ListenSeconds, bUrdf ? &Urdf : nullptr, Report);
    }

    Report->SetNumberField(TEXT("passed"), C.Passed);
    Report->SetNumberField(TEXT("failed"), C.Failed);
    Report->SetArrayField(TEXT("checks"), C.Lines);
    FString OutPath;
    if (FParse::Value(Cmd, TEXT("Out="), OutPath))
    {
        FString Text;
        FJsonSerializer::Serialize(Report, TJsonWriterFactory<>::Create(&Text));
        FFileHelper::SaveStringToFile(Text, *OutPath);
    }
    UE_LOG(LogLinkPoseProbe, Display, TEXT("LinkPoseProbe: %d passed, %d failed"), C.Passed, C.Failed);
    return C.Failed == 0 ? 0 : 1;
}
