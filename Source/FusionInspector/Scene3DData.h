#pragma once
#include "CoreMinimal.h"

/** A camera of the rig (for the frustums): pose in the ego frame and pinhole intrinsics. */
struct FScene3DCamera
{
	FString Name;
	FVector Pos = FVector::ZeroVector;      // ego frame, ISO 8855, metres
	FMatrix Rot = FMatrix::Identity;        // camera axes (x right, y down, z forward) -> ego, rows = ego axes
	float Fx = 1.f, Fy = 1.f, Cx = 0.f, Cy = 0.f, Width = 1600.f, Height = 900.f;
	/** Heading of the optical axis in the ego frame [rad, ISO: left positive]. */
	float Heading() const;
	/** Ego-frame direction of the viewing ray through pixel (U, V). */
	FVector PixelRay(float U, float V) const;
};

struct FScene3DSensor
{
	FString Name;
	FVector Pos = FVector::ZeroVector;      // ego frame, metres
	float Yaw = 0.f;                        // rad
};

/** nuScenes ground-truth box in the ego frame at the cycle tick. */
struct FScene3DBox
{
	FString Class;
	FVector Center = FVector::ZeroVector;   // metres
	FVector Size = FVector::OneVector;      // length, width, height
	float Yaw = 0.f;                        // rad, ISO
};

struct FScene3DCycle
{
	int32 Cycle = 0;
	double Time = 0.0;
	double LidarTime = -1.0;                // time of the sweep shown (-1: none)
	int32 Offset = 0, Count = 0;            // into Points
	TArray<FScene3DBox> Gt;
};

/** One LiDAR point, ego frame, ISO 8855, centimetres. */
struct FScene3DPoint
{
	int16 X, Y, Z;
	uint8 Intensity;
};

/**
 * Shared 3D scene data of the 3D view (Tools/export_scene3d.py, format "FusionInspector/scene3d-1"):
 * LiDAR sweep and ground truth per 50 ms cycle, plus the sensor rig.
 * Fused objects and sensor detections come from the data set itself (FFusionDataset).
 */
class FScene3DData
{
public:
	bool Load(const FString& JsonPath, FString& OutError);
	const FScene3DCycle* FindCycle(int32 Cycle) const;

	FString Scene;
	FVector EgoSize = FVector(4.084f, 1.73f, 1.562f);
	FVector EgoCenter = FVector(1.385f, 0.f, 0.781f);
	TArray<FScene3DCamera> Cameras;
	TArray<FScene3DSensor> Radars;
	FScene3DSensor Lidar;
	int32 FirstCycle = 1;
	TArray<FScene3DCycle> Cycles;
	TArray<FScene3DPoint> Points;
};
