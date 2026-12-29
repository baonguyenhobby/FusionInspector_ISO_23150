#include "CalibDataset.h"
#include "FusionInspector.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
	FString CellString(const TSharedPtr<FJsonValue>& V)
	{
		if (!V.IsValid()) return TEXT("-");
		switch (V->Type)
		{
		case EJson::String:  return V->AsString();
		case EJson::Number:  return FString::SanitizeFloat(V->AsNumber());
		case EJson::Boolean: return V->AsBool() ? TEXT("true") : TEXT("false");
		default:             return TEXT("-");
		}
	}
}

bool FCalibDataset::Load(const FString& JsonPath, FString& OutError)
{
	TArray<uint8> Bytes;
	if (!FFileHelper::LoadFileToArray(Bytes, *JsonPath))
	{
		OutError = FString::Printf(TEXT("Cannot read %s"), *JsonPath);
		return false;
	}
	const FUTF8ToTCHAR Converted(reinterpret_cast<const ANSICHAR*>(Bytes.GetData()), Bytes.Num());
	const FString Text(Converted.Length(), Converted.Get());

	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Text);
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		OutError = FString::Printf(TEXT("JSON parse error in %s: %s"), *JsonPath, *Reader->GetErrorMessage());
		return false;
	}
	FString Format;
	Root->TryGetStringField(TEXT("format"), Format);
	if (Format != TEXT("FusionInspector/calib-1"))
	{
		OutError = FString::Printf(TEXT("%s: expected format \"FusionInspector/calib-1\", found \"%s\""), *JsonPath, *Format);
		return false;
	}

	Folder = FPaths::GetPath(JsonPath);
	Root->TryGetStringField(TEXT("title"), Title);
	Root->TryGetStringField(TEXT("scene"), Scene);
	Root->TryGetStringField(TEXT("method"), Method);
	Root->TryGetStringField(TEXT("default_stage"), DefaultStage);
	Root->TryGetNumberField(TEXT("first_cycle"), FirstCycle);

	const TArray<TSharedPtr<FJsonValue>>* Size = nullptr;
	if (Root->TryGetArrayField(TEXT("atlas_size"), Size) && Size->Num() >= 2)
	{
		AtlasSize = FIntPoint((int32)(*Size)[0]->AsNumber(), (int32)(*Size)[1]->AsNumber());
	}
	const FVector2D Atlas((float)FMath::Max(1, AtlasSize.X), (float)FMath::Max(1, AtlasSize.Y));

	const TArray<TSharedPtr<FJsonValue>>* StageArray = nullptr;
	if (Root->TryGetArrayField(TEXT("stages"), StageArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *StageArray)
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			if (!O.IsValid()) continue;
			FCalibStage S;
			O->TryGetStringField(TEXT("key"), S.Key);
			O->TryGetStringField(TEXT("title"), S.Title);
			O->TryGetStringField(TEXT("branch"), S.Branch);
			O->TryGetStringField(TEXT("block"), S.Block);
			O->TryGetStringField(TEXT("tip"), S.Tip);
			const TArray<TSharedPtr<FJsonValue>>* Rect = nullptr;
			if (O->TryGetArrayField(TEXT("rect"), Rect) && Rect->Num() >= 4)
			{
				const float X = (*Rect)[0]->AsNumber(), Y = (*Rect)[1]->AsNumber();
				const float W = (*Rect)[2]->AsNumber(), H = (*Rect)[3]->AsNumber();
				S.UV = FBox2D(FVector2D(X, Y) / Atlas, FVector2D(X + W, Y + H) / Atlas);
				S.SizePx = FVector2D(W, H);
			}
			Stages.Add(S);
		}
	}

	const TArray<TSharedPtr<FJsonValue>>* DiagramArray = nullptr;
	if (Root->TryGetArrayField(TEXT("diagram"), DiagramArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *DiagramArray)
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			if (!O.IsValid()) continue;
			FCalibGroup G;
			O->TryGetStringField(TEXT("title"), G.Title);
			const TArray<TSharedPtr<FJsonValue>>* Keys = nullptr;
			if (O->TryGetArrayField(TEXT("stages"), Keys))
			{
				for (const TSharedPtr<FJsonValue>& K : *Keys)
				{
					const int32 Index = FindStage(K->AsString());
					if (Index != INDEX_NONE) { G.Stages.Add(Index); }
				}
			}
			if (G.Stages.Num() > 0) { Diagram.Add(G); }
		}
	}
	if (Diagram.Num() == 0 && Stages.Num() > 0)
	{
		FCalibGroup All;
		All.Title = TEXT("Stages");
		for (int32 i = 0; i < Stages.Num(); ++i) { All.Stages.Add(i); }
		Diagram.Add(All);
	}

	const TArray<TSharedPtr<FJsonValue>>* CycleArray = nullptr;
	if (Root->TryGetArrayField(TEXT("cycle_update"), CycleArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *CycleArray) { CycleUpdate.Add((int32)V->AsNumber()); }
	}

	const TArray<TSharedPtr<FJsonValue>>* UpdateArray = nullptr;
	if (Root->TryGetArrayField(TEXT("updates"), UpdateArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *UpdateArray)
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			if (!O.IsValid()) continue;
			FCalibUpdate U;
			O->TryGetNumberField(TEXT("t"), U.Time);
			O->TryGetStringField(TEXT("image"), U.Image);
			O->TryGetBoolField(TEXT("accepted"), U.bAccepted);
			const TArray<TSharedPtr<FJsonValue>>* Rows = nullptr;
			if (O->TryGetArrayField(TEXT("rows"), Rows))
			{
				for (const TSharedPtr<FJsonValue>& R : *Rows)
				{
					TArray<FString> Cells;
					for (const TSharedPtr<FJsonValue>& C : R->AsArray()) { Cells.Add(CellString(C)); }
					U.Rows.Add(MoveTemp(Cells));
				}
			}
			Updates.Add(MoveTemp(U));
		}
	}

	if (Stages.Num() == 0 || Updates.Num() == 0)
	{
		OutError = FString::Printf(TEXT("%s has no stages or no updates"), *JsonPath);
		return false;
	}
	UE_LOG(LogFusionInspector, Log, TEXT("Calibration data: %d stages, %d updates, %d cycles from %s"),
		Stages.Num(), Updates.Num(), CycleUpdate.Num(), *JsonPath);
	return true;
}

int32 FCalibDataset::UpdateForCycle(int32 Cycle) const
{
	const int32 Index = Cycle - FirstCycle;
	if (!CycleUpdate.IsValidIndex(Index)) return INDEX_NONE;
	const int32 U = CycleUpdate[Index];
	return Updates.IsValidIndex(U) ? U : INDEX_NONE;
}

int32 FCalibDataset::FindStage(const FString& Key) const
{
	for (int32 i = 0; i < Stages.Num(); ++i)
	{
		if (Stages[i].Key == Key) return i;
	}
	return INDEX_NONE;
}

FString FCalibDataset::ImagePath(int32 Update) const
{
	return Updates.IsValidIndex(Update) ? FPaths::Combine(Folder, Updates[Update].Image) : FString();
}
