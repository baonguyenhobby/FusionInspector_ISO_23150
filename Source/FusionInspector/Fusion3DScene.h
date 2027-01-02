#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DriveScene.h"
#include "Fusion3DScene.generated.h"

class FFusionDataset;
class FScene3DData;

/** Settings of the 3D view (its toolbar). */
struct FScene3DOptions
{
	bool bNight = false;            // dark colours
	float GapTime = 1.5f;           // path in yellow if the gap to the next vehicle is below 2 m + GapTime * speed
	bool operator==(const FScene3DOptions& O) const { return bNight == O.bNight && GapTime == O.GapTime; }
};

/** Text drawn by the 3D view next to a projected 3D point (selected object). */
struct FScene3DLabel
{
	FVector World = FVector::ZeroVector;
	FString Text;
	FLinearColor Color = FLinearColor::White;
	int32 ObjectId = -1;            // fused object (pickable, also without text)
};

/**
 * Content of the 3D view: turns one cycle into road markings, driven path, vehicles and warnings (FDriveFrame), in the ego frame
 * of that cycle. SFusion3DView paints it. Object centres and the camera are kept in UE units (ISO 8855 metres -> x*100, -y*100, z*100 cm).
 */
UCLASS(NotPlaceable, Transient)
class AFusion3DScene : public AActor
{
	GENERATED_BODY()

public:
	AFusion3DScene();

	void SetData(TSharedPtr<const FFusionDataset> InData, TSharedPtr<const FScene3DData> InScene);

	/** Prepares the cycle of data-set frame Frame. */
	void Rebuild(int32 Frame, int32 SelectedId, const FScene3DOptions& Options);

	/** Orbit camera: target (UE cm), yaw / pitch (deg), distance (cm), horizontal FOV (deg). */
	void SetView(const FVector& Target, float YawDeg, float PitchDeg, float Distance, float FovDeg);
	/** Width / height of the picture, used by Project(). */
	void SetAspect(float InAspect) { Aspect = FMath::Max(InAspect, 0.05f); }
	/** What to paint (ISO metres), filled by Rebuild(). */
	const FDriveFrame& GetDriveFrame() const { return DriveFrame; }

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
	UPROPERTY(VisibleAnywhere) USceneComponent* Root = nullptr;

	TSharedPtr<const FFusionDataset> Data;
	TSharedPtr<const FScene3DData> Scene;

	TArray<FScene3DLabel> Labels;
	TMap<int32, FVector> ObjectCenters;
	FString InfoText;
	FVector ViewPos = FVector::ZeroVector;
	FRotator ViewRot = FRotator::ZeroRotator;
	float FovDeg = 42.f;
	float Aspect = 16.f / 9.f;
	FDriveFrame DriveFrame;
};
