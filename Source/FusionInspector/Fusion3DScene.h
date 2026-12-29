#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Fusion3DScene.generated.h"

class FFusionDataset;
class FScene3DData;
class ULineBatchComponent;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;

/** What the 3D view draws (toolbar check boxes). */
struct FScene3DOptions
{
	bool bLidar = true;
	bool bLidarIntensity = false;   // colour by intensity instead of height
	bool bDetections = true;        // detection tables: radar points, BEVFusion boxes, camera rays
	bool bGroundTruth = true;
	bool bFrustums = true;
	bool bLabels = true;
	bool operator==(const FScene3DOptions& O) const
	{
		return bLidar == O.bLidar && bLidarIntensity == O.bLidarIntensity && bDetections == O.bDetections
			&& bGroundTruth == O.bGroundTruth && bFrustums == O.bFrustums && bLabels == O.bLabels;
	}
};

/** How a detection table is drawn in 3D, decided from its ISO signal IDs. */
enum class EScene3DTableDraw : uint8 { None, Boxes, Points, CameraRays };
struct FScene3DTableGeom
{
	EScene3DTableDraw Draw = EScene3DTableDraw::None;
	int32 X = -1, Y = -1, Z = -1, Yaw = -1, L = -1, W = -1, H = -1, Doppler = -1, Range = -1, Azimuth = -1, Elevation = -1, Sensor = -1;
};

/** Text drawn by the 3D view next to a projected 3D point (object IDs, sensor names). */
struct FScene3DLabel
{
	FVector World = FVector::ZeroVector;
	FString Text;
	FLinearColor Color = FLinearColor::White;
	int32 ObjectId = -1;            // fused object (pickable), -1 = plain label
};

/**
 * The 3D scene of the inspector, drawn with one ULineBatchComponent (points, lines, translucent boxes)
 * and rendered by a scene capture into a render target that SFusion3DView shows. Everything is drawn in
 * the ego frame of the selected cycle (ISO 8855 metres -> UE: x*100, -y*100, z*100 cm).
 * Only this actor is captured (show-only list), so the level content does not matter.
 */
UCLASS(NotPlaceable, Transient)
class AFusion3DScene : public AActor
{
	GENERATED_BODY()

public:
	AFusion3DScene();

	void SetData(TSharedPtr<const FFusionDataset> InData, TSharedPtr<const FScene3DData> InScene);

	/** Redraws the cycle of data-set frame Frame. Window = detection window (cycles) as in the tabs. */
	void Rebuild(int32 Frame, int32 SelectedId, int32 WindowCycles, const TArray<int32>& ChosenRows, const FScene3DOptions& Options);

	/** Orbit camera: target (UE cm), yaw / pitch (deg), distance (cm), horizontal FOV (deg). */
	void SetView(const FVector& Target, float YawDeg, float PitchDeg, float Distance, float FovDeg);
	/** Renders one frame into the render target, resized to Size (pixels) if needed. */
	void Capture(FIntPoint Size);
	UTextureRenderTarget2D* GetRenderTarget() const { return RenderTarget; }

	/** Projects a world point (UE cm) to 0..1 viewport coordinates; false if behind the camera. */
	bool Project(const FVector& World, FVector2D& OutUV) const;

	const TArray<FScene3DLabel>& GetLabels() const { return Labels; }
	FString GetInfoText() const { return InfoText; }
	/** World centre (UE cm) of a fused object in the current cycle. */
	bool GetObjectCenter(int32 Id, FVector& Out) const;
	/** Camera pose of a rig camera (for the "camera" view preset). */
	bool GetCameraView(int32 Index, FVector& OutPos, float& OutYawDeg) const;

	static FVector ToUE(const FVector& IsoMetres) { return FVector(IsoMetres.X * 100.f, -IsoMetres.Y * 100.f, IsoMetres.Z * 100.f); }

private:
	void DrawBox(const FVector& CenterIso, const FVector& SizeIso, float YawIso, const FLinearColor& Edge,
		float Thickness, const FColor& Fill, bool bSolid, bool bHeading);
	void DrawStatic(const FScene3DOptions& Options);
	// Direct appends to the batch arrays (ULineBatchComponent is MinimalAPI: its non-virtual draw functions are not exported)
	void AddLine(const FVector& A, const FVector& B, const FLinearColor& Color, float Thickness = 0.f, uint8 Depth = SDPG_World);
	void AddPoint(const FVector& P, const FLinearColor& Color, float Size, uint8 Depth = SDPG_World);
	void AddSolidBox(const FVector& HalfExtentCm, const FTransform& Xform, const FColor& Color);
	void ClearLines();

	UPROPERTY(VisibleAnywhere) USceneComponent* Root = nullptr;
	UPROPERTY(VisibleAnywhere) ULineBatchComponent* Lines = nullptr;
	UPROPERTY(VisibleAnywhere) USceneCaptureComponent2D* CaptureComponent = nullptr;
	UPROPERTY(Transient) UTextureRenderTarget2D* RenderTarget = nullptr;

	TSharedPtr<const FFusionDataset> Data;
	TSharedPtr<const FScene3DData> Scene;

	/** Rows of each detection table by cycle. */
	TArray<TMap<int32, TArray<int32>>> RowsByCycle;
	TArray<FScene3DTableGeom> Geom;

	TArray<FScene3DLabel> Labels;
	TMap<int32, FVector> ObjectCenters;
	FString InfoText;
	float FovDeg = 70.f;
};
