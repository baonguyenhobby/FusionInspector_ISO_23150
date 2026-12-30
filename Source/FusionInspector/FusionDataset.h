#pragma once
#include "CoreMinimal.h"

/** One ISO 23150 column: signal ID (Annex A), name and unit. */
struct FIsoColumn
{
	FString Id;
	FString Name;
	FString Unit;
	FString Label() const { return Unit.IsEmpty() ? Name : FString::Printf(TEXT("%s [%s]"), *Name, *Unit); }
};

/** A fused PMOI object in one cycle, with its outline in video pixels. */
struct FFusionObject
{
	int32 Id = -1;
	TArray<FVector2D> Poly;     // 4 corners, video pixel coordinates
	TArray<FString> Values;     // one per PMOI column
	FVector2D Center() const;
};

/** Where a detection-table row is drawn in a video frame. */
enum class EVisKind : uint8 { Point = 0, Rect = 1, Polygon = 2 };
struct FVisItem
{
	int32 Table = -1;
	int32 Row = -1;
	EVisKind Kind = EVisKind::Point;
	TArray<FVector2D> Pts;      // Point: 1, Rect: 2 (min, max), Polygon: N
};

/** Everything shown in one video frame (= one 50 ms fusion cycle). */
struct FFusionFrame
{
	int32 Cycle = 0;
	double Time = 0.0;
	TArray<FFusionObject> Objects;
	TArray<FVisItem> Vis;
};

/** Part of the picker label of a detection row: Prefix + cell + Suffix. */
struct FLabelPart { int32 Col = 0; FString Prefix; FString Suffix; };

/** A sensor-level table (e.g. RDI radar, CDI camera, BEVFusion objects), fully described by the data file. */
struct FDetectionTable
{
	FString Key, Title, Picker, Interface;
	FLinearColor Color = FLinearColor(0.f, 0.9f, 1.f);
	int32 CycleCol = 0;
	int32 RefCol = 5;                       // column holding the fused Object ID reference (A.4.3 or association)
	int32 MinWindow = 1;                    // minimum look-back in cycles (e.g. 10 for a 2 Hz input in a 20 Hz fusion)
	TArray<FLabelPart> Label;
	TArray<FIsoColumn> Columns;
	TArray<TArray<FString>> Rows;
	TArray<int32> Cycle;
	TArray<int32> ObjectRef;               // -1 = no reference
	TMap<int32, TArray<int32>> RowsByObject;
};

class FFusionDataset
{
public:
	bool Load(const FString& JsonPath, FString& OutError);

	FString Scene, DatasetName, Fusion, VideoFile;
	int32 VideoWidth = 1700, VideoHeight = 900, NumFrames = 0;
	double Fps = 20.0;
	/** The video does not contain the object list: show it as a table below the video ("ui_object_list" in the video block). */
	bool bUiObjectList = false;

	TArray<FIsoColumn> PmoiColumns;
	TArray<FFusionFrame> Frames;
	TArray<FDetectionTable> Tables;
	/** Tab order by key: "pmoi", "history" or a table key (e.g. "cdi", "rdi", "bev"). Missing tabs are appended. */
	TArray<FString> TabOrder;

	int32 ClampFrame(int32 F) const { return FMath::Clamp(F, 0, FMath::Max(0, Frames.Num() - 1)); }
	const FFusionObject* FindObject(int32 Frame, int32 Id) const;
	/** Returns the object ID under the video pixel, or -1. */
	int32 PickObject(int32 Frame, const FVector2D& VideoPx, float TolerancePx = 10.f) const;
	/** One-line description of a detection row for the picker. */
	FString RowLabel(int32 Table, int32 Row, int32 CurrentCycle) const;

	/** PMOI column indices used by the inspector. */
	static constexpr int32 PmoiCol_Id = 0, PmoiCol_Exist = 1, PmoiCol_Status = 4, PmoiCol_Class = 6,
		PmoiCol_X = 9, PmoiCol_Y = 10, PmoiCol_Vx = 18, PmoiCol_Vy = 19, PmoiCol_Movement = 22, PmoiCol_Sensors = 25;
};
