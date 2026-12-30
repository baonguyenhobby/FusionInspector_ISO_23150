#include "FusionDataset.h"
#include "FusionInspector.h"
#include "Misc/FileHelper.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
	FString FormatNumber(double V)
	{
		const double R = FMath::RoundToDouble(V);
		if (FMath::Abs(V - R) < 1e-9 && FMath::Abs(V) < 1e12)
		{
			return FString::Printf(TEXT("%lld"), (long long)R);
		}
		FString S = FString::Printf(TEXT("%.4f"), V);
		while (S.EndsWith(TEXT("0"))) { S = S.LeftChop(1); }
		if (S.EndsWith(TEXT("."))) { S = S.LeftChop(1); }
		return S;
	}

	FString ValueToString(const TSharedPtr<FJsonValue>& V)
	{
		if (!V.IsValid()) return TEXT("-");
		switch (V->Type)
		{
		case EJson::Number:  return FormatNumber(V->AsNumber());
		case EJson::String:  return V->AsString();
		case EJson::Boolean: return V->AsBool() ? TEXT("true") : TEXT("false");
		case EJson::Null:    return TEXT("-");
		default:             return TEXT("?");
		}
	}

	int32 ValueToInt(const TSharedPtr<FJsonValue>& V, int32 Default = -1)
	{
		return (V.IsValid() && V->Type == EJson::Number) ? (int32)V->AsNumber() : Default;
	}

	void ReadColumns(const TArray<TSharedPtr<FJsonValue>>& In, TArray<FIsoColumn>& Out)
	{
		for (const TSharedPtr<FJsonValue>& C : In)
		{
			const TArray<TSharedPtr<FJsonValue>>& A = C->AsArray();
			FIsoColumn Col;
			Col.Id = A.Num() > 0 ? A[0]->AsString() : FString();
			Col.Name = A.Num() > 1 ? A[1]->AsString() : FString();
			Col.Unit = A.Num() > 2 ? A[2]->AsString() : FString();
			Out.Add(Col);
		}
	}

	void ReadTable(const TSharedPtr<FJsonObject>& O, FDetectionTable& T)
	{
		O->TryGetStringField(TEXT("key"), T.Key);
		O->TryGetStringField(TEXT("title"), T.Title);
		O->TryGetStringField(TEXT("picker"), T.Picker);
		O->TryGetStringField(TEXT("interface"), T.Interface);
		O->TryGetNumberField(TEXT("cycle_col"), T.CycleCol);
		O->TryGetNumberField(TEXT("ref_col"), T.RefCol);
		O->TryGetNumberField(TEXT("min_window"), T.MinWindow);
		const TArray<TSharedPtr<FJsonValue>>* Color = nullptr;
		if (O->TryGetArrayField(TEXT("color"), Color) && Color->Num() >= 3)
		{
			T.Color = FLinearColor((*Color)[0]->AsNumber(), (*Color)[1]->AsNumber(), (*Color)[2]->AsNumber());
		}
		const TArray<TSharedPtr<FJsonValue>>* Label = nullptr;
		if (O->TryGetArrayField(TEXT("label"), Label))
		{
			for (const TSharedPtr<FJsonValue>& L : *Label)
			{
				const TArray<TSharedPtr<FJsonValue>>& A = L->AsArray();
				FLabelPart Part;
				Part.Col = A.Num() > 0 ? (int32)A[0]->AsNumber() : 0;
				Part.Prefix = A.Num() > 1 ? A[1]->AsString() : FString();
				Part.Suffix = A.Num() > 2 ? A[2]->AsString() : FString();
				T.Label.Add(Part);
			}
		}
		ReadColumns(O->GetArrayField(TEXT("columns")), T.Columns);
		const TArray<TSharedPtr<FJsonValue>>& Rows = O->GetArrayField(TEXT("rows"));
		T.Rows.Reserve(Rows.Num()); T.Cycle.Reserve(Rows.Num()); T.ObjectRef.Reserve(Rows.Num());
		for (const TSharedPtr<FJsonValue>& RowV : Rows)
		{
			const TArray<TSharedPtr<FJsonValue>>& R = RowV->AsArray();
			TArray<FString>& Cells = T.Rows.AddDefaulted_GetRef();
			Cells.Reserve(R.Num());
			for (const TSharedPtr<FJsonValue>& V : R) { Cells.Add(ValueToString(V)); }
			const int32 Index = T.Rows.Num() - 1;
			T.Cycle.Add(R.IsValidIndex(T.CycleCol) ? ValueToInt(R[T.CycleCol], 0) : 0);
			const int32 Ref = R.IsValidIndex(T.RefCol) ? ValueToInt(R[T.RefCol], -1) : -1;
			T.ObjectRef.Add(Ref);
			if (Ref >= 0) { T.RowsByObject.FindOrAdd(Ref).Add(Index); }
		}
	}

	bool PointInPolygon(const TArray<FVector2D>& Poly, const FVector2D& P)
	{
		bool bInside = false;
		for (int32 i = 0, j = Poly.Num() - 1; i < Poly.Num(); j = i++)
		{
			const FVector2D& A = Poly[i];
			const FVector2D& B = Poly[j];
			if (((A.Y > P.Y) != (B.Y > P.Y)) && (P.X < (B.X - A.X) * (P.Y - A.Y) / (B.Y - A.Y) + A.X))
			{
				bInside = !bInside;
			}
		}
		return bInside;
	}
}

FVector2D FFusionObject::Center() const
{
	FVector2D C(0, 0);
	for (const FVector2D& P : Poly) { C += P; }
	return Poly.Num() > 0 ? C / Poly.Num() : C;
}

bool FFusionDataset::Load(const FString& JsonPath, FString& OutError)
{
	TArray<uint8> Bytes;
	if (!FFileHelper::LoadFileToArray(Bytes, *JsonPath))
	{
		OutError = FString::Printf(TEXT("Cannot read %s"), *JsonPath);
		return false;
	}
	// The file is UTF-8 (signal names contain σ, ², –): convert explicitly.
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
	if (Format != TEXT("FusionInspector/2"))
	{
		OutError = FString::Printf(TEXT("%s has format '%s', expected FusionInspector/2 (re-export with Tools/export_inspector2.py)"), *JsonPath, *Format);
		return false;
	}

	Root->TryGetStringField(TEXT("scene"), Scene);
	Root->TryGetStringField(TEXT("dataset"), DatasetName);
	Root->TryGetStringField(TEXT("fusion"), Fusion);
	const TSharedPtr<FJsonObject> Video = Root->GetObjectField(TEXT("video"));
	VideoFile = Video->GetStringField(TEXT("file"));
	VideoWidth = Video->GetIntegerField(TEXT("width"));
	VideoHeight = Video->GetIntegerField(TEXT("height"));
	Fps = Video->GetNumberField(TEXT("fps"));
	NumFrames = Video->GetIntegerField(TEXT("frames"));
	Video->TryGetBoolField(TEXT("ui_object_list"), bUiObjectList);

	ReadColumns(Root->GetArrayField(TEXT("pmoi_columns")), PmoiColumns);
	const TArray<TSharedPtr<FJsonValue>>* Order = nullptr;
	if (Root->TryGetArrayField(TEXT("tab_order"), Order))
	{
		for (const TSharedPtr<FJsonValue>& V : *Order) { TabOrder.Add(V->AsString()); }
	}
	for (const TSharedPtr<FJsonValue>& TV : Root->GetArrayField(TEXT("tables")))
	{
		ReadTable(TV->AsObject(), Tables.AddDefaulted_GetRef());
	}

	for (const TSharedPtr<FJsonValue>& FV : Root->GetArrayField(TEXT("frames")))
	{
		const TSharedPtr<FJsonObject> FO = FV->AsObject();
		FFusionFrame& F = Frames.AddDefaulted_GetRef();
		F.Cycle = FO->GetIntegerField(TEXT("cycle"));
		F.Time = FO->GetNumberField(TEXT("t"));
		for (const TSharedPtr<FJsonValue>& OV : FO->GetArrayField(TEXT("objects")))
		{
			const TSharedPtr<FJsonObject> OO = OV->AsObject();
			FFusionObject& O = F.Objects.AddDefaulted_GetRef();
			O.Id = OO->GetIntegerField(TEXT("id"));
			const TArray<TSharedPtr<FJsonValue>>& P = OO->GetArrayField(TEXT("poly"));
			for (int32 i = 0; i + 1 < P.Num(); i += 2) { O.Poly.Add(FVector2D(P[i]->AsNumber(), P[i + 1]->AsNumber())); }
			for (const TSharedPtr<FJsonValue>& V : OO->GetArrayField(TEXT("v"))) { O.Values.Add(ValueToString(V)); }
		}
		// vis: [table, row, kind, coords...]
		for (const TSharedPtr<FJsonValue>& VV : FO->GetArrayField(TEXT("vis")))
		{
			const TArray<TSharedPtr<FJsonValue>>& A = VV->AsArray();
			if (A.Num() < 5) continue;
			FVisItem& Item = F.Vis.AddDefaulted_GetRef();
			Item.Table = (int32)A[0]->AsNumber();
			Item.Row = (int32)A[1]->AsNumber();
			Item.Kind = (EVisKind)FMath::Clamp((int32)A[2]->AsNumber(), 0, 2);
			for (int32 i = 3; i + 1 < A.Num(); i += 2) { Item.Pts.Add(FVector2D(A[i]->AsNumber(), A[i + 1]->AsNumber())); }
		}
	}
	if (NumFrames != Frames.Num())
	{
		UE_LOG(LogFusionInspector, Warning, TEXT("Video declares %d frames but data has %d"), NumFrames, Frames.Num());
		NumFrames = Frames.Num();
	}
	for (const FDetectionTable& T : Tables)
	{
		UE_LOG(LogFusionInspector, Log, TEXT("Table %s: %d rows, %d linked to fused objects"), *T.Title, T.Rows.Num(), T.RowsByObject.Num());
	}
	UE_LOG(LogFusionInspector, Log, TEXT("Loaded '%s': %d frames, %d tables"), *DatasetName, Frames.Num(), Tables.Num());
	return Frames.Num() > 0;
}

const FFusionObject* FFusionDataset::FindObject(int32 Frame, int32 Id) const
{
	if (!Frames.IsValidIndex(Frame)) return nullptr;
	for (const FFusionObject& O : Frames[Frame].Objects)
	{
		if (O.Id == Id) return &O;
	}
	return nullptr;
}

int32 FFusionDataset::PickObject(int32 Frame, const FVector2D& Px, float TolerancePx) const
{
	if (!Frames.IsValidIndex(Frame)) return -1;
	int32 Best = -1;
	float BestDist = TolerancePx;
	for (const FFusionObject& O : Frames[Frame].Objects)
	{
		if (PointInPolygon(O.Poly, Px)) return O.Id;     // click inside the box outline
		const float D = FVector2D::Distance(O.Center(), Px);
		if (D < BestDist) { BestDist = D; Best = O.Id; }  // small objects: nearest centre
	}
	return Best;
}

FString FFusionDataset::RowLabel(int32 TableIndex, int32 Row, int32 CurrentCycle) const
{
	if (!Tables.IsValidIndex(TableIndex)) return FString();
	const FDetectionTable& T = Tables[TableIndex];
	if (!T.Rows.IsValidIndex(Row)) return FString();
	const TArray<FString>& C = T.Rows[Row];
	auto Get = [&C](int32 i) { return C.IsValidIndex(i) ? C[i] : FString(); };
	FString Key;
	for (const FLabelPart& P : T.Label)
	{
		Key += FString::Printf(TEXT("%s%s%s   "), *P.Prefix, *Get(P.Col), *P.Suffix);
	}
	// rows start with: cycle, sensor ID, sensor cycle counter, time stamp, detection/object ID
	return FString::Printf(TEXT("Cycle %s  |  %s msg %s  |  #%s  |  %s%s"),
		*Get(0), *Get(1), *Get(2), *Get(4), *Key, T.Cycle[Row] == CurrentCycle ? TEXT("(this cycle)") : TEXT(""));
}
