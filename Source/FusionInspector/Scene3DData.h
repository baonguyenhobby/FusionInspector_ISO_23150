#pragma once
#include "CoreMinimal.h"

/** A camera of the rig: pose in the ego frame. */
struct FScene3DCamera
{
	FString Name;
	FVector Pos = FVector::ZeroVector;      // ego frame, ISO 8855, metres
	FMatrix Rot = FMatrix::Identity;        // camera axes (x right, y down, z forward) -> ego, rows = ego axes
	/** Heading of the optical axis in the ego frame [rad, ISO: left positive]. */
	float Heading() const;
};

/** Annotated box in the ego frame at the cycle tick. */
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
	TArray<FScene3DBox> Gt;
};

/** Road markings, driven path and speed of one recording (Tools/ts_drive.py), in a fixed ground frame [m]. */
struct FScene3DDriveStrip
{
	float Width = 0.15f;
	FVector2D Min = FVector2D(0.f, 0.f), Max = FVector2D(0.f, 0.f);
	TArray<FVector2D> Points;
};
struct FScene3DEgoPose
{
	FVector2D Pos = FVector2D(0.f, 0.f);
	float Yaw = 0.f;                        // rad, ISO
	float SpeedKmh = 0.f;
	float Departure = 0.f;                  // lane departure warning: s until the wheel touches the line, > 0 left, < 0 right, 0 none
};
struct FScene3DDriveSequence
{
	int32 FirstCycle = 1;
	TArray<FScene3DEgoPose> Ego;            // one per cycle
	TArray<FScene3DDriveStrip> Strips;
};

/**
 * Recording-specific data of the 3D view: ego vehicle, cameras and annotated boxes per 50 ms cycle (scene3d.json, format
 * "FusionInspector/scene3d-1", Tools/export_scene3d.py) plus road markings, path and speed (drive.json, Tools/ts_drive.py).
 * The LiDAR points that scene3d.json refers to are not read. Fused objects come from the data set itself (FFusionDataset).
 */
class FScene3DData
{
public:
	bool Load(const FString& JsonPath, FString& OutError);
	const FScene3DCycle* FindCycle(int32 Cycle) const;
	/** Optional drive.json next to scene3d.json (road markings, path, speed, lane departure). */
	bool LoadDrive(const FString& JsonPath);
	const FScene3DDriveSequence* FindDrive(int32 Cycle) const;

	FString Scene;
	FVector EgoSize = FVector(4.084f, 1.73f, 1.562f);
	FVector EgoCenter = FVector(1.385f, 0.f, 0.781f);
	TArray<FScene3DCamera> Cameras;
	int32 FirstCycle = 1;
	TArray<FScene3DCycle> Cycles;
	TArray<FScene3DDriveSequence> Drive;
};
