#pragma once

// link-pose-v1 receiver side, independent of any actor so the same code runs in
// the renderer (AArmRenderBridge) and in the CPU-only probe commandlet.
//
//   * ToUnreal()          -- the ONE place where the physics frame becomes Unreal's frame
//   * FUrdfModel          -- links + <visual> origins/meshes/colours read from the URDF
//   * FLinkPosePacket     -- one parsed datagram
//   * FLinkPoseReceiver   -- non-blocking UDP socket, drain it, newest packet wins

#include "CoreMinimal.h"

class FSocket;

namespace SimArm
{
/**
 * Physics world -> Unreal world.  (talk slide)
 *
 *   physics side (SPEC): right-handed, Z up, metres, quaternion [w, x, y, z]
 *   Unreal:              left-handed,  Z up, centimetres, FQuat(X, Y, Z, W)
 *
 * The two frames differ by a mirror of the Y axis (M = diag(1, -1, 1)) plus a unit scale:
 *
 *   position     p_ue = 100 * M * p          = (100 x, -100 y, 100 z)
 *   rotation     R_ue = M * R * M
 *   quaternion   q_ue = (w, -x, y, -z)       i.e. FQuat(-x, y, -z, w)
 *
 * Why the quaternion looks like that: a rotation by angle t about axis a becomes, after the
 * mirror, a rotation about the mirrored axis M a = (ax, -ay, az) by -t (mirrors flip handedness),
 * so (cos t/2, sin t/2 * a) -> (cos t/2, -sin t/2 * (ax, -ay, az)) = (w, -x, y, -z).
 *
 * Because R -> M R M is a group homomorphism, composing in either frame gives the same answer:
 * ToUnreal(A * B) == ToUnreal(A) * ToUnreal(B). That is why URDF visual origins and mesh
 * vertices can go through this same function and the component hierarchy stays correct
 * (verified numerically by `-run=LinkPoseProbe -SelfTest`).
 */
inline FTransform ToUnreal(const FVector& PositionMetres, const FQuat& RotationRH)
{
    const FVector P(100.0 * PositionMetres.X, -100.0 * PositionMetres.Y, 100.0 * PositionMetres.Z);
    const FQuat Q(-RotationRH.X, RotationRH.Y, -RotationRH.Z, RotationRH.W);
    return FTransform(Q.GetNormalized(), P, FVector::OneVector);
}

/** [w, x, y, z] as sent on the wire -> FQuat (still right-handed, no conversion). */
inline FQuat QuatFromWxyz(double W, double X, double Y, double Z)
{
    return FQuat(X, Y, Z, W);
}

/** URDF origin rpy (fixed axes X then Y then Z: R = Rz(yaw) Ry(pitch) Rx(roll)), right-handed. */
FQuat QuatFromUrdfRpy(double Roll, double Pitch, double Yaw);

struct FUrdfVisual
{
    FVector OriginXyz = FVector::ZeroVector;  // metres, right-handed, in the link frame
    FQuat OriginRot = FQuat::Identity;        // right-handed
    FString MeshStem;                         // "base_so101_v2" for assets/base_so101_v2.stl
    FLinearColor Color = FLinearColor(0.8F, 0.8F, 0.8F, 1.0F);
};

struct FUrdfJoint
{
    FString Name;
    FString Type;
    FString Parent;
    FString Child;
    FVector OriginXyz = FVector::ZeroVector;
    FQuat OriginRot = FQuat::Identity;
};

struct FUrdfLink
{
    FString Name;
    TArray<FUrdfVisual> Visuals;
};

struct FUrdfModel
{
    FString RobotName;
    TArray<FUrdfLink> Links;
    TArray<FUrdfJoint> Joints;

    bool LoadFromFile(const FString& Path, FString& OutError);
    const FUrdfLink* FindLink(const FString& Name) const;
    /** Every link's world pose (right-handed metres) with all joints at 0. Used before the first packet. */
    TMap<FString, FTransform> ZeroPoseRH() const;
};

struct FLinkPosePose
{
    FVector P = FVector::ZeroVector;  // metres, right-handed
    FQuat Q = FQuat::Identity;        // right-handed
};

struct FLinkPosePacket
{
    FString Schema;
    FString Source;
    int64 Seq = -1;
    double SimTime = 0.0;
    TMap<FString, FLinkPosePose> Links;
    TMap<FString, FLinkPosePose> Objects;

    /** Returns false on malformed JSON. A wrong schema parses fine; the caller checks Schema. */
    static bool Parse(const FString& Json, FLinkPosePacket& Out, FString& OutError);
};

/** Non-blocking UDP receiver: Drain() reads everything queued and keeps only the newest datagram. */
class FLinkPoseReceiver
{
public:
    ~FLinkPoseReceiver();
    bool Open(int32 Port, FString& OutError);
    void Close();
    bool IsOpen() const { return Socket != nullptr; }

    /** Reads every pending datagram. Returns true if at least one arrived; OutLatest is the last one. */
    bool Drain(FString& OutLatest, int32& OutDatagramsRead);

private:
    FSocket* Socket = nullptr;
};
}  // namespace SimArm
