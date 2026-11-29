#include "LinkPose.h"

#include "Common/UdpSocketBuilder.h"
#include "Dom/JsonObject.h"
#include "Interfaces/IPv4/IPv4Address.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "SocketSubsystem.h"
#include "Sockets.h"
#include "XmlFile.h"
#include "XmlNode.h"

namespace SimArm
{
FQuat QuatFromUrdfRpy(double Roll, double Pitch, double Yaw)
{
    // FQuat(axis, angle) and operator* are plain Hamilton algebra, so they are valid on
    // right-handed numbers too. A * B applies B first: Rz * Ry * Rx applies roll first.
    const FQuat Rx(FVector(1, 0, 0), Roll);
    const FQuat Ry(FVector(0, 1, 0), Pitch);
    const FQuat Rz(FVector(0, 0, 1), Yaw);
    return (Rz * Ry * Rx).GetNormalized();
}

namespace
{
bool ParseNumbers(const FString& Text, int32 Count, TArray<double>& Out)
{
    TArray<FString> Parts;
    Text.ParseIntoArrayWS(Parts);
    if (Parts.Num() != Count)
    {
        return false;
    }
    Out.Reset();
    for (const FString& Part : Parts)
    {
        Out.Add(FCString::Atod(*Part));
    }
    return true;
}

void ParseOrigin(const FXmlNode* Parent, FVector& OutXyz, FQuat& OutRot)
{
    OutXyz = FVector::ZeroVector;
    OutRot = FQuat::Identity;
    const FXmlNode* Origin = Parent ? Parent->FindChildNode(TEXT("origin")) : nullptr;
    if (Origin == nullptr)
    {
        return;
    }
    TArray<double> V;
    if (ParseNumbers(Origin->GetAttribute(TEXT("xyz")), 3, V))
    {
        OutXyz = FVector(V[0], V[1], V[2]);
    }
    if (ParseNumbers(Origin->GetAttribute(TEXT("rpy")), 3, V))
    {
        OutRot = QuatFromUrdfRpy(V[0], V[1], V[2]);
    }
}

bool ParseRgba(const FXmlNode* Material, FLinearColor& Out)
{
    const FXmlNode* Color = Material ? Material->FindChildNode(TEXT("color")) : nullptr;
    TArray<double> V;
    if (Color == nullptr || !ParseNumbers(Color->GetAttribute(TEXT("rgba")), 4, V))
    {
        return false;
    }
    Out = FLinearColor(V[0], V[1], V[2], V[3]);
    return true;
}

bool ReadPose(const TSharedPtr<FJsonObject>& Obj, FLinkPosePose& Out)
{
    const TArray<TSharedPtr<FJsonValue>>* P = nullptr;
    const TArray<TSharedPtr<FJsonValue>>* Q = nullptr;
    if (!Obj.IsValid() || !Obj->TryGetArrayField(TEXT("p"), P) || !Obj->TryGetArrayField(TEXT("q"), Q) ||
        P->Num() != 3 || Q->Num() != 4)
    {
        return false;
    }
    Out.P = FVector((*P)[0]->AsNumber(), (*P)[1]->AsNumber(), (*P)[2]->AsNumber());
    Out.Q = QuatFromWxyz((*Q)[0]->AsNumber(), (*Q)[1]->AsNumber(), (*Q)[2]->AsNumber(), (*Q)[3]->AsNumber());
    if (Out.P.ContainsNaN() || Out.Q.ContainsNaN() || Out.Q.SizeSquared() < 1e-12)
    {
        return false;
    }
    Out.Q.Normalize();
    return true;
}

void ReadPoseMap(const TSharedPtr<FJsonObject>& Root, const TCHAR* Field, TMap<FString, FLinkPosePose>& Out)
{
    const TSharedPtr<FJsonObject>* Map = nullptr;
    if (!Root->TryGetObjectField(Field, Map) || Map == nullptr || !Map->IsValid())
    {
        return;
    }
    for (const auto& Pair : (*Map)->Values)
    {
        const TSharedPtr<FJsonObject>* Entry = nullptr;
        FLinkPosePose Pose;
        if (Pair.Value.IsValid() && Pair.Value->TryGetObject(Entry) && ReadPose(*Entry, Pose))
        {
            Out.Add(FString(Pair.Key.ToView()), Pose);
        }
    }
}
}  // namespace

bool FUrdfModel::LoadFromFile(const FString& Path, FString& OutError)
{
    FXmlFile File;
    if (!File.LoadFile(Path))
    {
        OutError = FString::Printf(TEXT("cannot read URDF %s: %s"), *Path, *File.GetLastError());
        return false;
    }
    const FXmlNode* Robot = File.GetRootNode();
    if (Robot == nullptr || Robot->GetTag() != TEXT("robot"))
    {
        OutError = FString::Printf(TEXT("%s has no <robot> root"), *Path);
        return false;
    }
    RobotName = Robot->GetAttribute(TEXT("name"));
    Links.Reset();
    Joints.Reset();

    TMap<FString, FLinearColor> NamedMaterials;
    for (const FXmlNode* Node : Robot->GetChildrenNodes())
    {
        FLinearColor Color;
        if (Node->GetTag() == TEXT("material") && ParseRgba(Node, Color))
        {
            NamedMaterials.Add(Node->GetAttribute(TEXT("name")), Color);
        }
    }

    for (const FXmlNode* Node : Robot->GetChildrenNodes())
    {
        if (Node->GetTag() == TEXT("link"))
        {
            FUrdfLink& Link = Links.AddDefaulted_GetRef();
            Link.Name = Node->GetAttribute(TEXT("name"));
            for (const FXmlNode* Child : Node->GetChildrenNodes())
            {
                if (Child->GetTag() != TEXT("visual"))
                {
                    continue;
                }
                const FXmlNode* Geometry = Child->FindChildNode(TEXT("geometry"));
                const FXmlNode* Mesh = Geometry ? Geometry->FindChildNode(TEXT("mesh")) : nullptr;
                if (Mesh == nullptr)
                {
                    continue;  // SO-101 visuals are all meshes; primitives are not needed here
                }
                FUrdfVisual& Visual = Link.Visuals.AddDefaulted_GetRef();
                ParseOrigin(Child, Visual.OriginXyz, Visual.OriginRot);
                Visual.MeshStem = FPaths::GetBaseFilename(Mesh->GetAttribute(TEXT("filename")));
                if (const FXmlNode* Material = Child->FindChildNode(TEXT("material")))
                {
                    if (!ParseRgba(Material, Visual.Color))
                    {
                        if (const FLinearColor* Named = NamedMaterials.Find(Material->GetAttribute(TEXT("name"))))
                        {
                            Visual.Color = *Named;
                        }
                    }
                }
            }
        }
        else if (Node->GetTag() == TEXT("joint"))
        {
            const FXmlNode* Parent = Node->FindChildNode(TEXT("parent"));
            const FXmlNode* Child = Node->FindChildNode(TEXT("child"));
            if (Parent == nullptr || Child == nullptr)
            {
                continue;  // e.g. a <joint> inside <transmission>
            }
            FUrdfJoint& Joint = Joints.AddDefaulted_GetRef();
            Joint.Name = Node->GetAttribute(TEXT("name"));
            Joint.Type = Node->GetAttribute(TEXT("type"));
            Joint.Parent = Parent->GetAttribute(TEXT("link"));
            Joint.Child = Child->GetAttribute(TEXT("link"));
            ParseOrigin(Node, Joint.OriginXyz, Joint.OriginRot);
        }
    }
    if (Links.IsEmpty())
    {
        OutError = FString::Printf(TEXT("%s has no links"), *Path);
        return false;
    }
    return true;
}

const FUrdfLink* FUrdfModel::FindLink(const FString& Name) const
{
    return Links.FindByPredicate([&Name](const FUrdfLink& L) { return L.Name == Name; });
}

TMap<FString, FTransform> FUrdfModel::ZeroPoseRH() const
{
    // FTransform composition is also plain algebra; "A * B" means apply A, then B.
    TMap<FString, FTransform> World;
    TSet<FString> Children;
    for (const FUrdfJoint& J : Joints)
    {
        Children.Add(J.Child);
    }
    for (const FUrdfLink& L : Links)
    {
        if (!Children.Contains(L.Name))
        {
            World.Add(L.Name, FTransform::Identity);  // root (base_link) is the world origin
        }
    }
    bool bProgress = true;
    while (bProgress)
    {
        bProgress = false;
        for (const FUrdfJoint& J : Joints)
        {
            const FTransform* ParentWorld = World.Find(J.Parent);
            if (ParentWorld != nullptr && !World.Contains(J.Child))
            {
                World.Add(J.Child, FTransform(J.OriginRot, J.OriginXyz) * (*ParentWorld));
                bProgress = true;
            }
        }
    }
    return World;
}

bool FLinkPosePacket::Parse(const FString& Json, FLinkPosePacket& Out, FString& OutError)
{
    TSharedPtr<FJsonObject> Root;
    const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
    if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
    {
        OutError = TEXT("malformed JSON");
        return false;
    }
    Out = FLinkPosePacket();
    Root->TryGetStringField(TEXT("schema"), Out.Schema);
    Root->TryGetStringField(TEXT("source"), Out.Source);
    double Seq = -1.0;
    Root->TryGetNumberField(TEXT("seq"), Seq);
    Out.Seq = static_cast<int64>(Seq);
    Root->TryGetNumberField(TEXT("sim_time"), Out.SimTime);
    ReadPoseMap(Root, TEXT("links"), Out.Links);
    ReadPoseMap(Root, TEXT("objects"), Out.Objects);
    return true;
}

FLinkPoseReceiver::~FLinkPoseReceiver()
{
    Close();
}

bool FLinkPoseReceiver::Open(int32 Port, FString& OutError)
{
    Close();
    Socket = FUdpSocketBuilder(TEXT("LinkPoseV1"))
                 .AsNonBlocking()
                 .AsReusable()
                 .BoundToAddress(FIPv4Address::Any)
                 .BoundToPort(static_cast<uint16>(Port))
                 .WithReceiveBufferSize(1 * 1024 * 1024);
    if (Socket == nullptr)
    {
        OutError = FString::Printf(TEXT("cannot bind UDP port %d"), Port);
        return false;
    }
    return true;
}

void FLinkPoseReceiver::Close()
{
    if (Socket != nullptr)
    {
        Socket->Close();
        ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
        Socket = nullptr;
    }
}

bool FLinkPoseReceiver::Drain(FString& OutLatest, int32& OutDatagramsRead)
{
    OutDatagramsRead = 0;
    if (Socket == nullptr)
    {
        return false;
    }
    // Drain everything that queued up since the last frame and keep only the last datagram:
    // a renderer must show the newest state, never replay a backlog.
    TArray<uint8> Buffer;
    TArray<uint8> Latest;
    uint32 Pending = 0;
    while (Socket->HasPendingData(Pending))
    {
        Buffer.SetNumUninitialized(FMath::Clamp<uint32>(Pending, 1, 65536));
        int32 Read = 0;
        if (!Socket->Recv(Buffer.GetData(), Buffer.Num(), Read) || Read <= 0)
        {
            break;
        }
        ++OutDatagramsRead;
        Latest = TArray<uint8>(Buffer.GetData(), Read);
    }
    if (Latest.IsEmpty())
    {
        return false;
    }
    Latest.Add(0);
    OutLatest = FString(UTF8_TO_TCHAR(reinterpret_cast<const char*>(Latest.GetData())));
    return true;
}
}  // namespace SimArm
