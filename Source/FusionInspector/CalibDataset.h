#pragma once
#include "CoreMinimal.h"

/** One Fig. 3.2 stage picture: a cell of the per-update atlas image. */
struct FCalibStage
{
	FString Key, Title, Branch, Block, Tip;
	FBox2D UV = FBox2D(FVector2D(0.f, 0.f), FVector2D(1.f, 1.f));   // cell inside the atlas, 0..1
	FVector2D SizePx = FVector2D(640.f, 360.f);
};

/** A block of the diagram (e.g. "LiDAR branch"): stage indices drawn left to right with arrows. */
struct FCalibGroup
{
	FString Title;
	TArray<int32> Stages;
};

/** One calibration update: when its result is available, its atlas image and its key/value rows. */
struct FCalibUpdate
{
	double Time = 0.0;            // inspector time base (cycle k ends at t = 0.05 k)
	FString Image;                // atlas file name, relative to the data folder
	bool bAccepted = false;       // candidate applied (true) or current extrinsics kept
	TArray<TArray<FString>> Rows; // Stage | Quantity | Value
};

/**
 * Data of the "Extrinsic calibration" tab (Tools/export_calib.py, format "FusionInspector/calib-1"):
 * the online line-based LiDAR-camera calibration of the book's Section 3.2 / Fig. 3.2, one update
 * every few cycles, each cycle mapped to the newest update available at that cycle.
 */
class FCalibDataset
{
public:
	bool Load(const FString& JsonPath, FString& OutError);

	/** Newest update available at the end of this fusion cycle, or INDEX_NONE. */
	int32 UpdateForCycle(int32 Cycle) const;
	int32 FindStage(const FString& Key) const;
	FString ImagePath(int32 Update) const;

	FString Folder, Title, Scene, Method, DefaultStage;
	FIntPoint AtlasSize = FIntPoint(2560, 1080);
	TArray<FCalibStage> Stages;
	TArray<FCalibGroup> Diagram;
	int32 FirstCycle = 1;
	TArray<int32> CycleUpdate;
	TArray<FCalibUpdate> Updates;
};
