#pragma once
#include "CoreMinimal.h"

/**
 * "Drive" style of the 3D view: a calm driver display (light ground, lane markings, driven path, simple vehicle shapes)
 * as the 3D view of the inspector. Pure geometry: turns one cycle and a camera into
 * screen-space triangles in painting order, which SFusion3DViewport draws with Slate. No material, light or asset is needed.
 * All input is in the ego frame, ISO 8855 (x forward, y left, z up), metres; everything stands on the plane z = 0.
 */
enum class EDriveShape : uint8 { Car, Van, Truck, Trailer, Bus, Pedestrian, Bicycle };

struct FDriveObject
{
	int32 Id = -1;
	EDriveShape Shape = EDriveShape::Car;
	FVector2D Pos = FVector2D(0.f, 0.f);   // box centre
	float Yaw = 0.f, L = 4.5f, W = 1.8f, H = 1.5f;
	bool bSelected = false;
	bool bLead = false;                    // next vehicle on the driven path: drawn darker
	bool bEgo = false;
};

/** Painted road marking: centre line and width. */
struct FDriveStrip
{
	float Width = 0.15f;
	TArray<FVector2D> Points;
};

struct FDriveFrame
{
	TArray<FDriveObject> Objects;
	TArray<FDriveStrip> Strips;
	TArray<FVector2D> Path;                // from the front of the ego vehicle forwards
	float PathWidth = 2.f;
	float SpeedKmh = -1.f;                 // < 0: unknown
	int32 Lead = -1;                       // index in Objects of the next vehicle on the path
	float LeadGap = -1.f;                  // bumper to bumper [m]
	bool bGapTooSmall = false;             // path in yellow
	float Departure = 0.f;                 // s until a front wheel touches a lane line: > 0 left, < 0 right, 0 = no warning
};

struct FDriveCamera
{
	FVector Pos = FVector(-20.f, 0.f, 15.f);
	float Yaw = 0.f, Pitch = -0.4f;        // rad, ISO (yaw to the left, pitch up)
	float FovH = 0.9f;                     // rad
	FVector2D Size = FVector2D(1280.f, 720.f);
};

struct FDriveVertex
{
	FVector2D P;
	FLinearColor C;                        // sRGB values 0..1 and alpha
};

/** Triangles of one painting step. */
struct FDriveBatch
{
	TArray<FDriveVertex> V;
	TArray<int32> I;
};

/** Width of the lane-departure field as a fraction of the picture width. */
constexpr float DriveAlertWidth = 0.15f;

/** Triangles of the whole picture, back to front. Dark = night colours. */
void BuildDrivePicture(const FDriveFrame& Frame, const FDriveCamera& Camera, bool bDark, TArray<FDriveBatch>& Out);
